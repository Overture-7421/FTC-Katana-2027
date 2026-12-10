package org.firstinspires.ftc.teamcode;

import com.bylazar.gamepad.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

public class TeleOpMode extends CommandOpMode {
    public MyRobot.Alliance alliance;
    public MyRobot robot;
    public GamepadEx gamepad;
    public TeleOpMode(MyRobot.Alliance allianceColor){
        alliance = allianceColor;
    }

    @Override
    public void initialize() {
        super.reset();
        gamepad = new GamepadEx(gamepad1);
        robot = new MyRobot(alliance, hardwareMap, gamepad);
        robot.initTeleOp();
    }

    @Override
    public void run(){
        robot.run();
    }

    @Override
    public void end(){
        robot.onEnd();
    }
}
