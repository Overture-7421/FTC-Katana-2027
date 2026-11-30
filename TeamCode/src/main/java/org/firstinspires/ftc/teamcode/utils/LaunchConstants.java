package org.firstinspires.ftc.teamcode.utils;

import com.seattlesolvers.solverslib.util.InterpLUT;

public class LaunchConstants {
	public static final InterpLUT DistanceToShooter = new InterpLUT();
	public static final InterpLUT DistanceToHood = new InterpLUT();
	public static final InterpLUT DistanceToTimeOfFlight = new InterpLUT();

	static {
		DistanceToShooter.add(24.3, 1150.0);
		DistanceToShooter.add(30.2, 1200.0);
		DistanceToShooter.add(35.6, 1275.0);
		DistanceToShooter.add(40.4, 1325.0);
		DistanceToShooter.add(45.4, 1350.0);
		DistanceToShooter.add(50.9, 1350.0);
		DistanceToShooter.add(54.0, 1375.0);
		DistanceToShooter.add(59.2, 1375.0);
		DistanceToShooter.add(64.1, 1375.0);
		DistanceToShooter.createLUT();

		DistanceToHood.add(24.3, 0.50);
		DistanceToHood.add(30.2, 0.30);
		DistanceToHood.add(35.6, -0.10);
		DistanceToHood.add(40.4, -0.30);
		DistanceToHood.add(45.4, -0.45);
		DistanceToHood.add(50.9, -0.60);
		DistanceToHood.add(54.0, -0.70);
		DistanceToHood.add(59.2, -0.75);
		DistanceToHood.add(64.1, -0.75);
		DistanceToHood.createLUT();

		DistanceToTimeOfFlight.add(25.4, 0.50);
		DistanceToTimeOfFlight.add(30.8, 0.31);
		DistanceToTimeOfFlight.add(35.4, 0.34);
		DistanceToTimeOfFlight.add(40.2, 0.29);
		DistanceToTimeOfFlight.add(45.5, 0.31);
		DistanceToTimeOfFlight.add(50.6, 0.43);
		DistanceToTimeOfFlight.add(55.5, 0.52);
		DistanceToTimeOfFlight.add(60.0, 0.53);
		DistanceToTimeOfFlight.add(65.8, 0.55);
		DistanceToTimeOfFlight.createLUT();
	}
}
