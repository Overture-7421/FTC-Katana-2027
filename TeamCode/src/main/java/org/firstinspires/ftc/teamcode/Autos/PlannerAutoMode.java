package org.firstinspires.ftc.teamcode.Autos;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.AnnotatedOpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.planner.PlannerAuto;
import org.firstinspires.ftc.teamcode.planner.PlannerFiles;

/** Puts every auto made in Overture Planner on the Driver Station, once for each alliance. */
public class PlannerAutoMode extends CommandOpMode {
	private final String autoName;
	private final MyRobot.Alliance alliance;
	private MyRobot robot;

	public PlannerAutoMode(String autoName, MyRobot.Alliance alliance) {
		this.autoName = autoName;
		this.alliance = alliance;
	}

	@OpModeRegistrar
	public static void register(Context context, AnnotatedOpModeManager manager) {
		for (String name : PlannerFiles.autoNames(context)) {
			String group = PlannerFiles.folderOf(context, name, "Planner");
			for (MyRobot.Alliance alliance : MyRobot.Alliance.values()) {
				manager.register(new OpModeMeta.Builder()
						.setName(name + " - " + alliance)
						.setGroup(group)
						.setFlavor(OpModeMeta.Flavor.AUTONOMOUS)
						.build(), new PlannerAutoMode(name, alliance));
			}
		}
	}

	@Override
	public void initialize() {
		super.reset();
		robot = new MyRobot(alliance, hardwareMap, new GamepadEx(gamepad1));
		PlannerAuto auto = new PlannerAuto(hardwareMap.appContext, autoName, alliance == MyRobot.Alliance.Blue,
				robot.getFollower(), robot.plannerCommands(), robot.getChassis());
		robot.initAuto(auto.getStart());
		// Scheduling starts the first step, so without this its timer would already run during Init.
		schedule(new SequentialCommandGroup(new WaitUntilCommand(this::isStarted), auto.getCommand()));
	}

	@Override
	public void run() {
		robot.run();
	}

	@Override
	public void end() {
		if (robot != null)
			robot.onEnd();
	}
}
