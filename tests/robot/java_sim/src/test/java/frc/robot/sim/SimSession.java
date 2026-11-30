// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.util.TempoTrackingMonitor;
import frc.robot.util.VirtualSubsystem;

/**
 * Scriptable control surface for the headless sim: one object that can enable/disable the robot,
 * teleport it, shove it mid-run, force mechanism activity states, pick the alliance, run any
 * command for N seconds, and read back the tracking diagnostics. Everything a sim experiment needs,
 * without re-writing the tick loop each time.
 *
 * <p>Wraps the shared {@link SimRobot} fixture (one RobotContainer per JVM; build.gradle forks a
 * JVM per test class, so each test class gets a clean drivetrain). Typical use:
 *
 * <pre>{@code
 * SimSession sim = SimSession.get();
 * sim.teleport(new Pose2d(1.75, 4.03, Rotation2d.kZero));
 * sim.forceIntake(RobotState.IntakeActivity.INTAKING);       // held every tick
 * SimSession.RunResult r = sim.runAuto(routine, 12.0);
 * assertTrue(r.travelledM() > 1.0);
 * assertEquals(0, sim.monitor().contactEvents());
 * }</pre>
 */
public final class SimSession {

  /** Per-tick observer for custom experiments (shove schedules, assertions, captures). */
  public interface TickHook {
    void tick(int tickIndex, Pose2d pose);
  }

  /** Aggregate facts from one {@link #run}: what a test usually asserts on. */
  public record RunResult(
      double travelledM, Pose2d endPose, boolean commandFinished, int ticksRun) {}

  private static SimSession instance;

  private final RobotContainer container;
  private RobotState.SuperstructureActivity forcedSuperstructure = null;
  private RobotState.IntakeActivity forcedIntake = null;

  private SimSession() {
    container = SimRobot.get();
  }

  public static synchronized SimSession get() {
    if (instance == null) {
      instance = new SimSession();
    }
    return instance;
  }

  public RobotContainer container() {
    return container;
  }

  public Drive drive() {
    return container.drive();
  }

  /** the live TempoDiag monitor (tracking error, contacts, command-path mismatch). */
  public TempoTrackingMonitor monitor() {
    return container.trackingMonitor();
  }

  // world control

  /** Teleport the robot: pose estimator and the maple-sim physics body (via Drive.setPose). */
  public void teleport(Pose2d pose) {
    drive().setPose(pose);
  }

  /** Displace the robot in place: the S4-style physical shove (heading preserved). */
  public void shove(double dxM, double dyM) {
    drive().setPose(drive().getPose().plus(new Transform2d(dxM, dyM, Rotation2d.kZero)));
  }

  /** Pick the DS alliance station (e.g. {@code AllianceStationID.Red1}). Takes effect next tick. */
  public void setAllianceStation(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
  }

  /**
   * hold a superstructure activity every tick (the busy states that trip the teleop speed
   * multiplier). {@code null} releases it back to the real subsystem.
   */
  public void forceSuperstructure(RobotState.SuperstructureActivity activity) {
    forcedSuperstructure = activity;
  }

  /** hold an intake activity every tick. {@code null} releases it. */
  public void forceIntake(RobotState.IntakeActivity activity) {
    forcedIntake = activity;
  }

  // robot mode

  public void enableAutonomous() {
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  public void enableTeleop() {
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  public void disable() {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.notifyNewData();
    drive().stop();
  }

  // ticking

  /**
   * one 20 ms sim step: forced activities -> VirtualSubsystems -> CommandScheduler (subsystem
   * periodics + commands) -> maple-sim physics -> sim clock. The forced activity is applied before
   * the scheduler so Drive.periodic (registered first) evaluates its state from it, even though the
   * real Intake/Superstructure periodics overwrite it later in the same tick.
   */
  public void tick() {
    if (forcedSuperstructure != null) {
      RobotState.getInstance().setSuperstructureActivity(forcedSuperstructure);
    }
    if (forcedIntake != null) {
      RobotState.getInstance().setIntakeActivity(forcedIntake);
    }
    VirtualSubsystem.periodicAll();
    CommandScheduler.getInstance().run();
    container.updateSimulation();
    SimHooks.stepTiming(0.02);
  }

  /** tick with nothing scheduled: settle physics, let periodics run. */
  public void coast(double seconds) {
    int n = (int) Math.ceil(seconds / 0.02);
    for (int i = 0; i < n; i++) {
      tick();
    }
  }

  /** enable autonomous, schedule the command, and run it (up to {@code seconds}). */
  public RunResult runAuto(Command command, double seconds) {
    enableAutonomous();
    return run(command, seconds, null);
  }

  /**
   * schedule {@code command} and tick until it finishes or {@code seconds} of sim time elapse.
   * Robot must already be enabled (see {@link #runAuto}/{@link #enableTeleop}). The optional hook
   * fires after every tick with the current tick index and pose.
   */
  public RunResult run(Command command, double seconds, TickHook hook) {
    CommandScheduler.getInstance().schedule(command);
    Pose2d previous = drive().getPose();
    double travelled = 0.0;
    int ticks = (int) (seconds / 0.02);
    int i = 0;
    for (; i < ticks; i++) {
      tick();
      Pose2d now = drive().getPose();
      travelled += now.getTranslation().getDistance(previous.getTranslation());
      previous = now;
      if (hook != null) {
        hook.tick(i, now);
      }
      if (!command.isScheduled()) {
        break;
      }
    }
    return new RunResult(travelled, drive().getPose(), !command.isScheduled(), i);
  }
}
