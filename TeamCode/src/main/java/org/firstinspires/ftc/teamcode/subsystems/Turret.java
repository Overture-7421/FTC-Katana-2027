package org.firstinspires.ftc.teamcode.subsystems;

import android.os.SystemClock;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;

import org.firstinspires.ftc.teamcode.utils.TurretMath;

@Configurable
public class Turret extends SubsystemBase {
	public static final String OCTOQUAD_NAME = "octoquad";
	public static final String LEFT_SERVO_NAME = "turretLeft";
	public static final String RIGHT_SERVO_NAME = "turretRight";
	public static final int ENCODER1_CHANNEL = 4;
	public static final int ENCODER2_CHANNEL = 5;

	public static int encoderMinUs = 1;
	public static int encoderMaxUs = 1024;
	public static boolean encoder1Inverted = true;
	public static boolean encoder2Inverted = true;
	public static double encoder1OffsetTurns = 0.45605;
	public static double encoder2OffsetTurns = -0.00000;
	public static boolean leftServoInverted = false;
	public static boolean rightServoInverted = false;
	public static int servoFrameUs = 5000;

	public static double kP = 0.02;
	public static double kD = 0.0015;
	public static double kS = 0.13;
	public static double kV = 0.164;
	public static double kSTracking = 0.025;
	public static double movingSpeedDeg = 10.0;
	public static double trackingRateDeg = 5.0;
	public static double maxPower = 1.0;
	public static double rangeOfErrorDeg = 2.0;
	public static double holdErrorDeg = 3.0;
	public static double stallPower = 0.25;
	public static double stallMoveDeg = 2.0;
	public static double stallSec = 1.0;
	public static double stallRestSec = 2.0;

	public static double forwardLimitDeg = 180.0;
	public static double reverseLimitDeg = -180.0;
	public static double hardLimitMarginDeg = 15.0;
	public static double turretOffsetX = 3.522;
	public static double turretOffsetY = 0.0;

	public static double maxEncoder2ResidualDeg = 20.0;
	public static int pulseSlackUs = 25;
	public static int maxBadReads = 5;

	private final OctoQuad octoQuad;
	private final CRServoEx leftServo;
	private final CRServoEx rightServo;
	private final PIDController controller = new PIDController(kP, 0.0, kD);
	private final OctoQuad.EncoderDataBlock encoderData = new OctoQuad.EncoderDataBlock();
	private final TelemetryManager telemetry = PanelsTelemetry.INSTANCE.getTelemetry();

	private double aimRate = 0.0;
	private double lastPower = 0.0;
	private double stallAngle = 0.0;
	private long stallSince = 0;
	private long restUntil = 0;
	private double speed = 0.0;
	private double speedAngle = 0.0;
	private long speedTime = 0;
	private boolean active = false;
	private boolean settled = false;
	private double turretAngle = 0.0;
	private double targetAngle = 0.0;
	private int badReads = 1000;
	private String lastFault = "no read yet";

	public Turret(HardwareMap hardwareMap) {
		octoQuad = hardwareMap.get(OctoQuad.class, OCTOQUAD_NAME);
		configureOctoQuad(octoQuad);

		leftServo = createServo(hardwareMap, LEFT_SERVO_NAME);
		rightServo = createServo(hardwareMap, RIGHT_SERVO_NAME);

		readEncoders();
		targetAngle = Range.clip(turretAngle, reverseLimitDeg, forwardLimitDeg);
	}

	private static CRServoEx createServo(HardwareMap hardwareMap, String name) {
		CRServoEx servo = new CRServoEx(hardwareMap, name);
		servo.setPwm(new PwmControl.PwmRange(500, 2500, servoFrameUs));
		servo.getServo().setPower(0);
		return servo;
	}

	public static void configureOctoQuad(OctoQuad oq) {
		oq.setChannelBankConfig(OctoQuad.ChannelBankConfig.BANK1_QUADRATURE_BANK2_PULSE_WIDTH);
		oq.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
		oq.setSingleChannelPulseWidthParams(ENCODER1_CHANNEL,
				new OctoQuad.ChannelPulseWidthParams(encoderMinUs, encoderMaxUs));
		oq.setSingleChannelPulseWidthParams(ENCODER2_CHANNEL,
				new OctoQuad.ChannelPulseWidthParams(encoderMinUs, encoderMaxUs));
		oq.setSingleChannelPulseWidthTracksWrap(ENCODER1_CHANNEL, false);
		oq.setSingleChannelPulseWidthTracksWrap(ENCODER2_CHANNEL, false);
		SystemClock.sleep(50);
	}

	@Override
	public void periodic() {
		boolean goodRead = readEncoders();
		long now = System.nanoTime();
		if (goodRead)
			measureSpeed(now);

		double power = 0.0;
		if (!active) {
			controller.reset();
		} else if (goodRead) {
			power = limitPower(calculatePower());
			lastPower = power;
		} else if (isHealthy()) {
			power = lastPower;
		}
		setPower(protectFromStall(power, now));

		// telemetry.addData("Turret Angle", turretAngle);
		// telemetry.addData("Turret Target", targetAngle);
		// telemetry.addData("Turret Power", power);
		// telemetry.addData("Turret AimRate deg/s", Math.toDegrees(aimRate));
		telemetry.addData("Turret Health",
				now < restUntil ? "STALLED, RETRYING" : isHealthy() ? "OK" : "FAULT: " + lastFault);
		aimRate = 0.0;
	}

	private double calculatePower() {
		double error = targetAngle - turretAngle;
		boolean tracking = Math.abs(Math.toDegrees(aimRate)) > trackingRateDeg;
		updateSettled(error, tracking);

		double power = pidPower(tracking);
		if (tracking)
			power += trackingPower();
		return power;
	}

	private void updateSettled(double error, boolean tracking) {
		if (Math.abs(error) < rangeOfErrorDeg || (isStopped() && Math.abs(error) < holdErrorDeg))
			settled = true;
		else if (tracking || Math.abs(error) > holdErrorDeg)
			settled = false;
	}

	private double pidPower(boolean tracking) {
		controller.setPID(kP, 0.0, kD);
		controller.setOpenF(tracking ? 0.0 : kS);
		controller.setTolerance(settled ? holdErrorDeg : rangeOfErrorDeg);
		double power = controller.calculate(turretAngle, targetAngle);
		return controller.atSetPoint() ? 0.0 : power;
	}

	private double trackingPower() {
		boolean moving = speed * Math.signum(aimRate) > movingSpeedDeg;
		return aimRate * kV + Math.signum(aimRate) * (moving ? kSTracking : kS);
	}

	private double limitPower(double power) {
		power = Range.clip(power, -maxPower, maxPower);
		if (turretAngle > forwardLimitDeg + hardLimitMarginDeg)
			power = Math.min(power, 0.0);
		if (turretAngle < reverseLimitDeg - hardLimitMarginDeg)
			power = Math.max(power, 0.0);
		return power;
	}

	private double protectFromStall(double power, long now) {
		if (now < restUntil)
			power = 0.0;
		if (Math.abs(power) < stallPower || Math.abs(turretAngle - stallAngle) > stallMoveDeg) {
			stallAngle = turretAngle;
			stallSince = now;
		} else if (now - stallSince > stallSec * 1e9) {
			restUntil = now + (long) (stallRestSec * 1e9);
		}
		return power;
	}

	private void setPower(double power) {
		leftServo.set(leftServoInverted ? -power : power);
		rightServo.set(rightServoInverted ? -power : power);
	}

	private void measureSpeed(long now) {
		speed = speedTime == 0 ? 0.0 : (turretAngle - speedAngle) / ((now - speedTime) / 1e9);
		speedAngle = turretAngle;
		speedTime = now;
	}

	private boolean isStopped() {
		return Math.abs(speed) < movingSpeedDeg;
	}

	public Command goToAngle(double angleDeg) {
		return new RunCommand(() -> setTargetAngle(angleDeg), this).interruptOn(this::isAtPosition);
	}

	public InstantCommand stop() {
		return new InstantCommand(() -> active = false, this);
	}

	public Pose getTurretPose(Pose robot) {
		double cos = Math.cos(robot.heading());
		double sin = Math.sin(robot.heading());
		return new Pose(robot.x() + turretOffsetX * cos - turretOffsetY * sin,
				robot.y() + turretOffsetX * sin + turretOffsetY * cos,
				robot.heading() + Math.toRadians(turretAngle));
	}

	public Pose getRobotPose(Pose pivot, double heading) {
		double cos = Math.cos(heading);
		double sin = Math.sin(heading);
		return new Pose(pivot.x() - turretOffsetX * cos + turretOffsetY * sin,
				pivot.y() - turretOffsetX * sin - turretOffsetY * cos, heading);
	}

	public void aimAtFieldPosition(Pose robot, Pose target) {
		Pose pivot = getTurretPose(robot);
		double aim = TurretMath.wrap180(Math.toDegrees(
				Math.atan2(target.y() - pivot.y(), target.x() - pivot.x()) - robot.heading()));
		setTargetAngle(TurretMath.convertToClosestBoundedTurretAngleDegrees(
				aim, turretAngle, forwardLimitDeg, reverseLimitDeg));
	}

	public void setAimRate(double radPerSec) {
		aimRate = radPerSec;
	}

	public void setTargetAngle(double angleDeg) {
		targetAngle = Range.clip(angleDeg, reverseLimitDeg, forwardLimitDeg);
		active = true;
	}

	public double getAngle() {
		return turretAngle;
	}

	public double getTargetAngle() {
		return targetAngle;
	}

	public boolean isAtPosition() {
		return isHealthy() && Math.abs(targetAngle - turretAngle) < (settled ? holdErrorDeg : rangeOfErrorDeg);
	}

	public boolean isHealthy() {
		return badReads < maxBadReads;
	}

	private boolean readEncoders() {
		octoQuad.readAllEncoderData(encoderData);
		int pulse1 = encoderData.positions[ENCODER1_CHANNEL];
		int pulse2 = encoderData.positions[ENCODER2_CHANNEL];

		if (!encoderData.crcOk)
			return fault("I2C CRC error");
		if (!pulseInRange(pulse1, encoderMinUs, encoderMaxUs))
			return fault("encoder 1 no signal / out of range");
		if (!pulseInRange(pulse2, encoderMinUs, encoderMaxUs))
			return fault("encoder 2 no signal / out of range");

		double encoder1Deg = TurretMath.encoderDegrees(pulse1, encoderMinUs, encoderMaxUs, encoder1Inverted,
				encoder1OffsetTurns);
		double encoder2Deg = TurretMath.encoderDegrees(pulse2, encoderMinUs, encoderMaxUs, encoder2Inverted,
				encoder2OffsetTurns);

		double angle = TurretMath.calculateTurretAngleDegrees(encoder1Deg, encoder2Deg);
		if (Math.abs(TurretMath.encoder2ResidualDegrees(angle, encoder2Deg)) > maxEncoder2ResidualDeg) {
			return fault("encoders disagree (slipped gear or bad offset?)");
		}

		if (badReads < 1000) {
			angle += TurretMath.UNIQUE_RANGE_DEG * Math.round((turretAngle - angle) / TurretMath.UNIQUE_RANGE_DEG);
		}
		turretAngle = angle;
		badReads = 0;
		return true;
	}

	private boolean fault(String why) {
		lastFault = why;
		badReads++;
		return false;
	}

	private static boolean pulseInRange(int us, int min, int max) {
		return us > 0 && us >= min - pulseSlackUs && us <= max + pulseSlackUs;
	}
}
