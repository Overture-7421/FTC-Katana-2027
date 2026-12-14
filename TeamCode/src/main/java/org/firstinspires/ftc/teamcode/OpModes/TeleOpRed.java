package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOpMode;
import org.firstinspires.ftc.teamcode.MyRobot;

@TeleOp(name = "Teleop - Red", group = "Teleop")
public class TeleOpRed extends TeleOpMode {
	public TeleOpRed() {
		super(MyRobot.Alliance.Red);
	}
}
