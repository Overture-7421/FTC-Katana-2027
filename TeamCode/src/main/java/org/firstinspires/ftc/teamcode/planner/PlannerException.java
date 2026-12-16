package org.firstinspires.ftc.teamcode.planner;

/** An auto that cannot run, found while it loads (during Init), with a message for the Driver Station. */
public class PlannerException extends RuntimeException {
	public PlannerException(String message) {
		super(message);
	}

	public PlannerException(String message, Throwable cause) {
		super(message, cause);
	}
}
