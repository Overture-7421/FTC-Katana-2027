package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Robot;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Commands.Drive;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Arm;
import org.firstinspires.ftc.teamcode.subsystems.Camera;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intakedexer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

public class MyRobot extends Robot{

    public enum Alliance{
        Red,
        Blue
    }

    private final Intakedexer intakedexer;
    private final Chassis chassis;
    private final Turret turret;
    private final Shooter shooter;
    private final Hood hood;
    private final Arm arm;
    //private final Camera camera;

    private final Alliance alliance;
    private final GamepadEx gamepad;
    private final Follower follower;

    public MyRobot(Alliance alliance, HardwareMap hardwareMap, GamepadEx gamepad){
        this.gamepad = gamepad;
        this.alliance = alliance;
        follower = Constants.createFollower(hardwareMap);

        chassis = new Chassis(follower);
        arm = new Arm(hardwareMap);
        //camera = new Camera(hardwareMap);
        hood = new Hood(hardwareMap);
        intakedexer = new Intakedexer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
    }

    public Intakedexer getIntake() {
        return this.intakedexer;
    }
    public Shooter getShooter(){
        return this.shooter;
    }

    public Chassis getChassis(){
        return this.chassis;
    }

    public Arm getArm(){
        return this.arm;
    }

    public Hood getHood(){
        return this.hood;
    }

    public Turret getTurret(){
        return this.turret;
    }

    /*public Camera getCamera(){
        return this.camera;
    }*/

    public Follower getFollower() {
        return follower;
    }

    public void initTeleOp(){
        Pose start = alliance == Alliance.Red ? new Pose(9.2, 72, 0) : new Pose(134.8, 72, Math.PI);
        chassis.initPose(false, start);
        chassis.setDefaultCommand(new Drive(chassis, alliance, gamepad));

        gamepad.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(arm.toggleColibri());

        new Trigger(() ->  gamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.3)
                .whileActiveContinuous(intakedexer.intake());

        gamepad.getGamepadButton(GamepadKeys.Button.B)
                .whileActiveContinuous(intakedexer.outtake());
    }

    public void onEnd(){
        chassis.setLastPose();
    }
}
