package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOpMode;
import org.firstinspires.ftc.teamcode.MyRobot;

@TeleOp(name = "Teleop - Blue", group = "Teleop")
public class TeleOpBlue extends TeleOpMode {
	public TeleOpBlue() {
		super(MyRobot.Alliance.Blue);
	}
}
