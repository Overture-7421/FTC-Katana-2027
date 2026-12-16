package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

public class TargetingWhileMoving {

    public static Pose getMovingTarget(Pose target, Pose shooter, double vx, double vy) {
        double shotTime = getShotTime(target, shooter);

        for (int i = 0; ; i++) {
            Pose movingTarget = new Pose(target.x() - shotTime * vx, target.y() - shotTime * vy);
            double newShotTime = getShotTime(movingTarget, shooter);

            if (i == 4 || Math.abs(newShotTime - shotTime) <= 0.010) {
                return movingTarget;
            }
            shotTime = newShotTime;
        }
    }

    private static double getShotTime(Pose target, Pose shooter) {
        double distance = Math.hypot(target.x() - shooter.x(), target.y() - shooter.y());
        return LaunchConstants.DistanceToTimeOfFlight.get(distance);
    }
}
