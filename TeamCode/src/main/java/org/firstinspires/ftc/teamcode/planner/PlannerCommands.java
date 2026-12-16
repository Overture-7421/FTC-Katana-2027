package org.firstinspires.ftc.teamcode.planner;

import com.seattlesolvers.solverslib.command.Command;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

/**
 * The names the app can use, and what each one does on this robot. Overture Planner finds the names by reading the
 * source code, so write them as plain text: {@code .command("intake", ...)}.
 */
public class PlannerCommands {
	private final Map<String, DoubleFunction<Command>> commands = new HashMap<>();
	private final Map<String, BooleanSupplier> conditions = new HashMap<>();

	/** A command. The supplier has to make a new command every time, because an auto can use it more than once. */
	public PlannerCommands command(String name, Supplier<Command> maker) {
		return add(name, number -> maker.get());
	}

	/** A command that takes a number typed in the app, such as how many seconds to shoot. */
	public PlannerCommands numberCommand(String name, DoubleFunction<Command> maker) {
		return add(name, maker);
	}

	/** A yes/no question for the "If" step. It is asked when the auto gets to that step. */
	public PlannerCommands condition(String name, BooleanSupplier condition) {
		if (conditions.put(name, condition) != null)
			throw new PlannerException("Two conditions are called \"" + name + "\"");
		return this;
	}

	private PlannerCommands add(String name, DoubleFunction<Command> maker) {
		if (commands.put(name, maker) != null)
			throw new PlannerException("Two commands are called \"" + name + "\"");
		return this;
	}

	Command make(String name, double number) {
		DoubleFunction<Command> maker = commands.get(name);
		if (maker == null)
			throw new PlannerException("The code has no command called \"" + name + "\"");
		return maker.apply(number);
	}

	BooleanSupplier condition(String name) {
		BooleanSupplier condition = conditions.get(name);
		if (condition == null)
			throw new PlannerException("The code has no condition called \"" + name + "\"");
		return condition;
	}
}
