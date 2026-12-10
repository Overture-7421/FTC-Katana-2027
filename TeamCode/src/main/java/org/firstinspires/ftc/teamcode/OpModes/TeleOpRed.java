package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.TeleOpMode;

@TeleOp(name = "TeleOp - Red", group = "TeleOp")
public class TeleOpRed extends TeleOpMode {

    public TeleOpRed(){
        super(MyRobot.Alliance.Red);
    }

}
