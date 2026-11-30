// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import com.tempo.Composer;
import com.tempo.wpi.Pose;
import com.tempo.wpi.Setlist;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.auto.tempo.TempoRoutines;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;

/**
 * shared fixture for the SIMBOT validation scenarios. {@code forkEvery = 1} (see build.gradle)
 * gives each test class a fresh JVM and maple-sim drivetrain. maple-sim shares one drivetrain per
 * JVM and exposes no module-azimuth reset, so separate classes prevent module state from leaking
 * between scenarios. Baselines and thresholds live in docs/contributing/simValidation.md; record mode
 * prints one metrics row per scenario.
 */
abstract class SimScenario {
  protected static final double VISION_HZ = 15.0;

  protected static RobotContainer container;
  protected static Map<String, Command> autos;

  @BeforeAll
  static void init() {
    container = SimRobot.get();
    autos =
        new TempoRoutines(container.drive(), container.intake(), container.superstructure())
            .routines();
  }

  @BeforeEach
  void disableRobot() {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cancelCommands() {
    CommandScheduler.getInstance().cancelAll();
  }

  /**
   * a path authored for a measurement, not for a match.
   *
   * <p>Scenarios own their geometry so a change to a competition routine cannot silently move a
   * baseline; the thresholds below are only meaningful against a fixed path.
   */
  protected static Command path(String name, Composer composer) {
    return Setlist.named("Scenario/" + name).drive(composer).command();
  }

  /**
   * the two-leg reference path shared by S2, S4 and S5: (1.50, 4.00) via the hub to (2.00, 5.50).
   */
  protected static Command twoLegPath(String name) {
    return path(
        name,
        Composer.startAt(Pose.at(1.50, 4.00))
            .resetOdometry(true)
            // fixed limits keep the measurement envelope independent of robot config.
            .limits(new com.tempo.TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))
            .to(3.30, 4.00)
                .arrival(com.tempo.Arrival.STOP)
            .to(2.00, 5.50));
  }

  /** the routine the Tempo provider offers under {@code label}. */
  protected static Command auto(String label) {
    Command command = autos.get(label);
    if (command == null) {
      throw new IllegalArgumentException("no Tempo routine '" + label + "' in " + autos.keySet());
    }
    return command;
  }
}
