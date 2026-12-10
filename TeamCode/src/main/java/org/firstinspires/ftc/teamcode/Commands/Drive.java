package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.Gamepad;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.MyRobot.Alliance;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;

@Configurable
public class Drive extends CommandBase {
    private final Follower follower;
    private final Alliance alliance;
    private final GamepadEx gamepad;

    private double allianceMultiplier;
    public static double turnMultiplier = 0.85;
    public static double shootingTurnMultiplier = 0.25;
    public static double speedMultiplier = 1.0;

    public Drive(Chassis chassis, Alliance alliance, GamepadEx gamepad){
        this.follower = chassis.getFollower();
        this.gamepad = gamepad;
        this.alliance = alliance;
        addRequirements(chassis);
    }

    @Override
    public void initialize(){
        if (alliance == Alliance.Blue) {
            allianceMultiplier = -1;
        } else {
            allianceMultiplier = 1;
        }
    }

    @Override
    public void execute(){
        boolean isShooting = gamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.3;
        double turn = isShooting ? shootingTurnMultiplier : turnMultiplier;

        follower.manual(ManualDrive.fieldCentric(
                gamepad.getLeftY() * allianceMultiplier * speedMultiplier,
                -gamepad.getLeftX() * allianceMultiplier * speedMultiplier,
                -gamepad.getRightX() * turn,
                follower.pose().heading()));
    }
}

