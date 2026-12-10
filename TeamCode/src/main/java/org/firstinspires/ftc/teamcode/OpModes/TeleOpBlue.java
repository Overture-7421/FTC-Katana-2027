package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.TeleOpMode;

@TeleOp(name = "TeleOp - Blue", group = "TeleOp")
public class TeleOpBlue extends TeleOpMode {

    public TeleOpBlue(){
        super(MyRobot.Alliance.Blue);
    }
}
