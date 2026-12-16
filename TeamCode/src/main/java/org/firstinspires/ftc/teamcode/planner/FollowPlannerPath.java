package org.firstinspires.ftc.teamcode.planner;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Drives a path and runs its event markers on the way. A marker's command that is still going when the path ends is
 * stopped, so something that has to finish belongs in the auto as its own step.
 */
public class FollowPlannerPath extends CommandBase {
	private static class Event {
		final PlannerPath.Marker marker;
		final Command command;
		boolean started;
		boolean running;

		Event(PlannerPath.Marker marker, Command command) {
			this.marker = marker;
			this.command = command;
		}
	}

	private final Follower follower;
	private final PlannerPath path;
	private final FollowPathCommand follow;
	private final List<Event> events = new ArrayList<>();
	private double place;
	private int lastIndex;
	private long startTime;

	public FollowPlannerPath(Follower follower, PlannerPath path, PlannerCommands commands, Subsystem... drive) {
		this.follower = follower;
		this.path = path;
		follow = new FollowPathCommand(follower, path.path, true, path.speed);
		addRequirements(drive);
		for (PlannerPath.Marker marker : path.markers) {
			Command command = commands.make(marker.command, marker.number);
			if (!Collections.disjoint(command.getRequirements(), getRequirements()))
				throw new PlannerException("\"" + marker.command + "\" drives the robot, so it cannot be a marker on the path \""
						+ path.name + "\"");
			events.add(new Event(marker, command));
		}
		for (Event event : events)
			m_requirements.addAll(event.command.getRequirements());
	}

	@Override
	public void initialize() {
		place = 0;
		lastIndex = 0;
		startTime = System.nanoTime();
		for (Event event : events) {
			event.started = false;
			event.running = false;
		}
		follow.initialize();
	}

	@Override
	public void execute() {
		follow.execute();
		updatePlace();
		for (Event event : events) {
			if (!event.started && place >= event.marker.at)
				start(event);
			if (event.running) {
				event.command.execute();
				if (event.command.isFinished())
					stop(event, false);
				else if (place >= event.marker.end)
					stop(event, true);
			}
		}
	}

	@Override
	public void end(boolean interrupted) {
		for (Event event : events) {
			if (event.running)
				stop(event, true);
		}
		follow.end(interrupted || !follow.isFinished());
	}

	@Override
	public boolean isFinished() {
		return follow.isFinished() || (path.timeout > 0 && System.nanoTime() - startTime > path.timeout * 1e9);
	}

	private void updatePlace() {
		if (!follower.following()) {
			if (follower.holding())
				place = path.segmentCount;
			return;
		}
		int index = follower.pathIndex();
		if (index < 0)
			return;
		if (index >= path.segmentCount) {
			place = path.segmentCount;
			return;
		}
		// On the loop where Pedro goes on to the next curve, its progress can still be that of the curve it finished.
		double along = index == lastIndex ? follower.parametricCompletion() : 0;
		lastIndex = index;
		place = Math.max(place, index + along);
	}

	private void start(Event event) {
		for (Event other : events) {
			if (other.running && !Collections.disjoint(other.command.getRequirements(), event.command.getRequirements()))
				stop(other, true);
		}
		event.started = true;
		event.running = true;
		event.command.initialize();
	}

	private void stop(Event event, boolean interrupted) {
		event.running = false;
		event.command.end(interrupted);
	}
}
