// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.Drive;

/**
 * shared SIMBOT fixture for the headless simulation tests. Builds exactly <b>one</b> {@link
 * RobotContainer} for the whole JVM; the WPILib/PathPlanner/Tempo singletons (CommandScheduler,
 * RobotState, AutoBuilder, the loaded game pack) are process-global, so every sim test must drive
 * the same robot. Constructing a second container would double-register subsystems and re-configure
 * AutoBuilder ("already been configured").
 */
final class SimRobot {
  private static RobotContainer container;

  private SimRobot() {}

  /** the one SIMBOT container, built (and Tempo configured) on first use. */
  static synchronized RobotContainer get() {
    if (container == null) {
      assertTrue(HAL.initialize(500, 0), "HAL initialization failed");
      Constants.robot = RobotType.SIMBOT;

      // pin the vision configuration. ValidationHarness models the camera itself (ground truth
      // plus seeded noise at a scenario-chosen rate), so a second, real vision IO wired by the
      // container would stack on top of it and move every baseline. Scenarios measure the
      // estimator under a vision model they control; TempoAutoSimTest covers the wired stacks.
      Constants.visionStack = Constants.Stack.TESTED;

      DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.notifyNewData();

      // Scenario geometry is fixed independently of the artifact season.
      com.tempo.Tempo.useGamePackForTesting(SimField.pack());
      com.tempo.Tempo.configure(Drive.tempoConfig());

      container = new RobotContainer();

      // RobotContainer's SIMBOT case routes RobotState's pose to maple-sim ground truth
      // ("perfect localization" for the interactive GUI). The validation scenarios exist to
      // measure the real estimator (odometry drift, vision-shove recovery), so clear it here;
      // headless tests always run against the genuine pose estimate.
      frc.robot.RobotState.getInstance().setSimTruePoseSupplier(null);
    }
    return container;
  }
}
