package org.firstinspires.ftc.teamcode.planner;

import android.content.Context;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Reads the files Overture Planner saves in TeamCode/src/main/assets/autos. */
public final class PlannerFiles {
	private static final int VERSION = 1;
	private static final String ROOT = "autos/";

	private PlannerFiles() {
	}

	/** The names of every auto made in the app. */
	public static List<String> autoNames(Context context) {
		List<String> names = new ArrayList<>();
		try {
			String[] files = context.getAssets().list(ROOT + "autos");
			if (files != null) {
				for (String file : files) {
					if (file.endsWith(".json"))
						names.add(file.substring(0, file.length() - ".json".length()));
				}
			}
		} catch (IOException e) {
			return names;
		}
		Collections.sort(names);
		return names;
	}

	/** The folder an auto is in, or the given text when it is in none (or cannot be read, which shows during Init). */
	public static String folderOf(Context context, String auto, String otherwise) {
		try {
			return readAuto(context, auto).optString("folder", otherwise);
		} catch (PlannerException e) {
			return otherwise;
		}
	}

	static JSONObject readPath(Context context, String name) {
		return read(context, "path", "paths/" + name + ".json", name);
	}

	static JSONObject readAuto(Context context, String name) {
		return read(context, "auto", "autos/" + name + ".json", name);
	}

	private static JSONObject read(Context context, String kind, String file, String name) {
		try (InputStream in = context.getAssets().open(ROOT + file)) {
			ByteArrayOutputStream bytes = new ByteArrayOutputStream();
			byte[] buffer = new byte[4096];
			int count;
			while ((count = in.read(buffer)) > 0)
				bytes.write(buffer, 0, count);
			JSONObject json = new JSONObject(new String(bytes.toByteArray(), "UTF-8"));
			if (json.getInt("version") != VERSION)
				throw new PlannerException("The " + kind + " \"" + name + "\" was saved by a different version of the planner");
			return json;
		} catch (IOException e) {
			throw new PlannerException("There is no " + kind + " called \"" + name + "\"", e);
		} catch (JSONException e) {
			throw new PlannerException("The " + kind + " \"" + name + "\" is damaged: " + e.getMessage(), e);
		}
	}
}
