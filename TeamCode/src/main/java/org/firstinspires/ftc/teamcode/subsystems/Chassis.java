package org.firstinspires.ftc.teamcode.subsystems;

import android.os.SystemClock;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.utils.PoseStorage;

public class Chassis extends SubsystemBase {
	private final Follower follower;
	private Pose startPose;
	private int startTries = 0;

	public Chassis(Follower follower) {
		this.follower = follower;
	}

	@Override
	public void periodic() {
		follower.update();
		if (startPose != null && (startPoseHolds() || ++startTries > 25))
			startPose = null;
	}

	public Follower getFollower() {
		return follower;
	}

	public void initPose(boolean isAuto, Pose starting) {
		startPose = PoseStorage.currentPose != null && !isAuto ? PoseStorage.currentPose : starting;
		follower.setPose(startPose);
		for (int i = 0; i < 5; i++) {
			SystemClock.sleep(20);
			follower.localizer.update();
			if (startPoseHolds())
				break;
		}
	}

	private boolean startPoseHolds() {
		Pose pose = follower.pose();
		boolean holds = Math.hypot(pose.x() - startPose.x(), pose.y() - startPose.y()) < 0.5;
		if (!holds)
			follower.setPose(startPose);
		return holds;
	}

	public void setLastPose() {
		PoseStorage.currentPose = follower.pose();
	}
}
