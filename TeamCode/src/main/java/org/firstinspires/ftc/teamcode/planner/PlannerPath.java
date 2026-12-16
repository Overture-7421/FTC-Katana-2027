package org.firstinspires.ftc.teamcode.planner;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import android.content.Context;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/**
 * One path from the app as a Pedro path. Places along it are counted in points: 0 is the first point, 1 the second,
 * 1.5 halfway along the curve after that.
 */
public class PlannerPath {
	/** Runs a command at one place, or between two when {@code end} is not NaN. */
	static class Marker {
		final double at;
		final double end;
		final String command;
		final double number;

		Marker(double at, double end, String command, double number) {
			this.at = at;
			this.end = end;
			this.command = command;
			this.number = number;
		}
	}

	public final String name;
	public final Path path;
	public final Pose start;
	/** Fraction of the robot's top speed, above 0 and up to 1. */
	public final double speed;
	/** The path gives up after this many seconds; 0 means never. */
	public final double timeout;
	final int segmentCount;
	final List<Marker> markers = new ArrayList<>();

	/** @param turned true for blue: the path is drawn for red and turned half way round the centre of the field */
	public static PlannerPath load(Context context, String name, boolean turned) {
		return new PlannerPath(name, PlannerFiles.readPath(context, name), turned);
	}

	PlannerPath(String name, JSONObject json, boolean turned) {
		this.name = name;
		try {
			JSONArray points = json.getJSONArray("points");
			JSONArray segments = json.getJSONArray("segments");
			segmentCount = segments.length();
			if (segmentCount < 1 || points.length() != segmentCount + 1)
				throw new PlannerException("The path \"" + name + "\" needs at least two points");

			Path[] bare = new Path[segmentCount];
			for (int i = 0; i < segmentCount; i++)
				bare[i] = segment(points, segments.getJSONArray(i), i, turned);

			Interpolator[] headings = headings(json.getJSONObject("heading"), bare, turned);
			Path[] finished = new Path[segmentCount];
			for (int i = 0; i < segmentCount; i++)
				finished[i] = bare[i].heading(headings[i]);

			path = segmentCount == 1 ? finished[0] : path(finished);
			start = finished[0].get(0);
			speed = Math.min(json.getDouble("speed"), 1.0);
			timeout = json.optDouble("timeout", 0);
			if (!(speed > 0))
				throw new PlannerException("The speed of the path \"" + name + "\" has to be more than 0");

			JSONArray list = json.getJSONArray("markers");
			for (int i = 0; i < list.length(); i++) {
				JSONObject marker = list.getJSONObject(i);
				markers.add(new Marker(marker.getDouble("at"),
						marker.isNull("end") ? Double.NaN : marker.getDouble("end"),
						marker.getString("command"), marker.optDouble("number", 0)));
			}
		} catch (JSONException e) {
			throw new PlannerException("The path \"" + name + "\" is damaged: " + e.getMessage(), e);
		}
	}

	private static Path segment(JSONArray points, JSONArray controls, int index, boolean turned) throws JSONException {
		Pose from = point(points.getJSONObject(index), turned);
		Pose to = point(points.getJSONObject(index + 1), turned);
		switch (controls.length()) {
			case 0:
				return line(from, to);
			case 1:
				return curve(from, point(controls.getJSONObject(0), turned), to);
			default:
				return curve(from, point(controls.getJSONObject(0), turned),
						point(controls.getJSONObject(1), turned), to);
		}
	}

	private static Pose point(JSONObject json, boolean turned) throws JSONException {
		double x = json.getDouble("x");
		double y = json.getDouble("y");
		return turned ? new Pose(144 - x, 144 - y) : new Pose(x, y);
	}

	private static Interpolator[] headings(JSONObject json, Path[] paths, boolean turned) throws JSONException {
		Interpolator[] result = new Interpolator[paths.length];
		String mode = json.getString("mode");
		if (!mode.equals("targets")) {
			for (int i = 0; i < paths.length; i++)
				result[i] = mode.equals("backwards") ? Interpolator.tangent.reverse() : Interpolator.tangent;
			return result;
		}

		double[] lengths = new double[paths.length];
		double[] before = new double[paths.length];
		double total = 0;
		for (int i = 0; i < paths.length; i++) {
			before[i] = total;
			lengths[i] = paths[i].curve.length();
			total += lengths[i];
		}

		// Headings turn evenly with the distance driven and always the short way round, like Pedro's linear().
		JSONArray targets = json.getJSONArray("targets");
		double[] distance = new double[targets.length()];
		double[] heading = new double[targets.length()];
		for (int i = 0; i < distance.length; i++) {
			JSONObject target = targets.getJSONObject(i);
			double at = target.getDouble("at");
			int segment = Math.max(0, Math.min((int) at, paths.length - 1));
			double t = Math.max(0, Math.min(at - segment, 1));
			distance[i] = before[segment] + lengths[segment] * paths[segment].curve.pathCompletion(t);
			double radians = Math.toRadians(target.getDouble("degrees")) + (turned ? Math.PI : 0);
			heading[i] = i == 0 ? radians
					: heading[i - 1] + Math.IEEEremainder(radians - heading[i - 1], 2 * Math.PI);
		}
		if (distance.length == 0)
			throw new PlannerException("A path has no heading");

		for (int i = 0; i < paths.length; i++) {
			double startsAt = before[i];
			double length = lengths[i];
			result[i] = Interpolator.geometric(
					(curve, t) -> headingAt(startsAt + length * curve.pathCompletion(t), distance, heading));
		}
		return result;
	}

	private static double headingAt(double driven, double[] distance, double[] heading) {
		int next = 0;
		while (next < distance.length && distance[next] < driven)
			next++;
		double value;
		if (next == 0)
			value = heading[0];
		else if (next == distance.length)
			value = heading[next - 1];
		else
			value = heading[next - 1] + (heading[next] - heading[next - 1])
					* (driven - distance[next - 1]) / (distance[next] - distance[next - 1]);
		return Math.IEEEremainder(value, 2 * Math.PI);
	}
}
