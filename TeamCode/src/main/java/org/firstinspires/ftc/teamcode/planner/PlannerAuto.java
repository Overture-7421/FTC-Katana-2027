package org.firstinspires.ftc.teamcode.planner;

import android.content.Context;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Deque;

/** One auto from the app. Everything is loaded and checked here, so a mistake shows during Init and not mid-match. */
public class PlannerAuto {
	private final Context context;
	private final Follower follower;
	private final PlannerCommands commands;
	private final boolean turned;
	private final Subsystem[] drive;
	private final Deque<String> open = new ArrayDeque<>();
	private final String name;
	private final Command command;
	private Pose start;

	/**
	 * @param turned true for blue, see {@link PlannerPath#load}
	 * @param drive  the drivetrain subsystem, so that nothing else can drive while a path runs
	 */
	public PlannerAuto(Context context, String name, boolean turned, Follower follower, PlannerCommands commands,
			Subsystem... drive) {
		this.context = context;
		this.name = name;
		this.turned = turned;
		this.follower = follower;
		this.commands = commands;
		this.drive = drive;
		try {
			command = auto(name);
		} catch (JSONException e) {
			throw new PlannerException("The auto \"" + name + "\" is damaged: " + e.getMessage(), e);
		} catch (IllegalArgumentException e) {
			throw new PlannerException("The auto \"" + name + "\" runs two things at once on the same subsystem", e);
		}
		if (start == null)
			throw new PlannerException("The auto \"" + name + "\" has no path, so the robot cannot know where it starts");
	}

	public Command getCommand() {
		return command;
	}

	/** Where the first path begins. */
	public Pose getStart() {
		return start;
	}

	private Command auto(String auto) throws JSONException {
		if (open.contains(auto))
			throw new PlannerException("The auto \"" + auto + "\" runs itself");
		open.push(auto);
		Command result = sequence(PlannerFiles.readAuto(context, auto).getJSONArray("steps"));
		open.pop();
		return result;
	}

	private Command sequence(JSONArray steps) throws JSONException {
		return new SequentialCommandGroup(steps(steps));
	}

	private Command[] steps(JSONArray steps) throws JSONException {
		Command[] result = new Command[steps.length()];
		for (int i = 0; i < result.length; i++)
			result[i] = step(steps.getJSONObject(i));
		return result;
	}

	private Command step(JSONObject step) throws JSONException {
		String type = step.getString("type");
		switch (type) {
			case "path":
				PlannerPath path = PlannerPath.load(context, step.getString("path"), turned);
				if (start == null)
					start = path.start;
				return new FollowPlannerPath(follower, path, commands, drive);
			case "command":
				return commands.make(step.getString("command"), step.optDouble("number", 0));
			case "wait":
				return new WaitCommand((long) (step.getDouble("seconds") * 1000));
			case "auto":
				return auto(step.getString("auto"));
			case "if":
				return new ConditionalCommand(sequence(step.getJSONArray("then")), sequence(step.getJSONArray("else")),
						commands.condition(step.getString("condition")));
			case "sequence":
				return sequence(step.getJSONArray("steps"));
			case "parallel":
				return new ParallelCommandGroup(steps(step.getJSONArray("steps")));
			case "race":
			case "deadline":
				Command[] group = steps(step.getJSONArray("steps"));
				if (group.length == 0)
					throw new PlannerException("The auto \"" + name + "\" has an empty group");
				return type.equals("race") ? new ParallelRaceGroup(group)
						: new ParallelDeadlineGroup(group[0], Arrays.copyOfRange(group, 1, group.length));
			default:
				throw new PlannerException("The auto \"" + name + "\" has a step this code does not know: " + type);
		}
	}
}
