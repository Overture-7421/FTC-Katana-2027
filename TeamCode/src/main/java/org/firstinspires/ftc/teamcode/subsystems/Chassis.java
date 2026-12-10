package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.utils.PoseStorage;

public class Chassis extends SubsystemBase {

    private final Follower follower;
    private Pose startPose;

    public Chassis(Follower follower){
        this.follower = follower;
    }

    @Override
    public void periodic(){
        follower.update();
    }

    public void initPose(boolean isAuto, Pose starting){
        startPose = PoseStorage.currentPose != null && !isAuto ? PoseStorage.currentPose : starting;
        follower.setPose(startPose);
    }

    public Follower getFollower() {
        return follower;
    }

    public void setLastPose(){
        PoseStorage.currentPose = follower.pose();
    }
}
