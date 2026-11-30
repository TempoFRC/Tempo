// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.drive.ModuleIOMapleSim;
import frc.robot.util.TempoTrackingMonitor;
import frc.robot.util.VirtualSubsystem;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * runs one auto in the SIMBOT physics sim and measures it against maple-sim ground truth.
 *
 * <p>Vision: SIMBOT wires no vision IO, so the harness optionally simulates a pose camera: ground
 * truth + seeded noise fed through {@code drive.addVisionMeasurement} at {@code visionHz}. Without
 * it, a physical shove is invisible to the estimator (encoders can't see a skid) and the replanner
 * could never recover; with it, S4 models the real recovery story. S5 sets {@code visionHz = 0} to
 * measure raw odometry drift.
 *
 * <h2>Per-scenario JVM isolation</h2>
 *
 * <p>each scenario is its own test class ({@code extends SimScenario}), and {@code forkEvery = 1}
 * (see build.gradle) forks a fresh JVM per test class. maple-sim shares one drivetrain per JVM and
 * exposes no public module-state reset (it caches per-module steer azimuth + a field-relative
 * module-speed vector for its centripetal-friction term). A fresh JVM gives each scenario a
 * drivetrain initialized independently of other scenarios.
 *
 * <p>each {@link #run} call seeds the body and pose estimator at the start pose, then ticks the
 * disabled sim for {@link #SETTLE_TICKS} cycles before scheduling the auto. Those ticks let the
 * physical plant relax to rest before measurement begins. The auto's {@code resetOdometry}
 * re-anchors the estimator during initialize(). The simulation steer loop starts from rest; see the
 * sim-gain notes in {@code PhoenixUtil} and {@code ModuleIOTalonFXSim}.
 */
public final class ValidationHarness {

  private static final double TICK_S = 0.02;
  // actual noise injected onto the simulated camera measurement (truth + Gaussian).
  private static final double VISION_SIGMA_XY_M = 0.02;
  private static final double VISION_SIGMA_THETA_RAD = 0.01;
  // Estimator standard deviations are independent of injected noise: 5x for XY and 10x
  // for heading. This permits the S4 shove correction without overcorrecting clean S1 and S5
  // odometry.
  private static final double VISION_ESTIMATOR_STDDEV_XY_M = 0.1;
  private static final double VISION_ESTIMATOR_STDDEV_THETA_RAD = 0.1;

  /**
   * number of 20 ms ticks to run with the robot disabled before scheduling the auto. 20 ticks = 400
   * ms, enough for maple-sim's internal velocity integrator to drain to near-zero before
   * measurement. Per-scenario JVM isolation provides fresh drivetrain state independently.
   */
  private static final int SETTLE_TICKS = 20;

  /** Per-run metrics measured against maple-sim ground truth. */
  public record ValidationResult(
      double maxTrackingErrorM,
      double maxOdometryDriftM,
      double finalPoseErrorM,
      double finalPoseErrorRad,
      double completionTimeS,
      boolean completed) {

    /** one Markdown table row for docs/contributing/simValidation.md. */
    public String row(String scenario) {
      return String.format(
          "| %s | %.3f | %.3f | %.3f | %.3f | %.2f | %s |",
          scenario,
          maxTrackingErrorM,
          maxOdometryDriftM,
          finalPoseErrorM,
          finalPoseErrorRad,
          completionTimeS,
          completed ? "yes" : "no");
    }
  }

  /** Mid-run disturbance: teleport the simulated chassis by (dx, dy) at {@code atTimeS}. */
  public record Shove(double atTimeS, double dxM, double dyM) {}

  /** one post-step coherent acquisition point from the authoritative simulation loop. */
  public record TickSnapshot(
      int tickIndex,
      long acquisitionTimeNs,
      double simTimeS,
      Pose2d truthPose,
      Pose2d estimatedPose,
      List<Pose2d> plannedPath,
      TempoTrackingMonitor.DiagnosticSnapshot monitorSnapshot,
      List<ModuleIOMapleSim.VoltageSnapshot> moduleVoltages,
      double busVoltageV,
      long controllerNs,
      long totalTickNs) {
    public TickSnapshot {
      if (tickIndex < 0
          || acquisitionTimeNs < 0
          || !Double.isFinite(simTimeS)
          || truthPose == null
          || estimatedPose == null
          || plannedPath == null
          || moduleVoltages == null
          || moduleVoltages.size() != 4
          || !Double.isFinite(busVoltageV)
          || busVoltageV <= 0.0
          || controllerNs < 0
          || totalTickNs < controllerNs) {
        throw new IllegalArgumentException("invalid coherent tick snapshot");
      }
      plannedPath = List.copyOf(plannedPath);
      moduleVoltages = List.copyOf(moduleVoltages);
    }
  }

  /** No-throw observation hook; the run overload without a sink delegates to a no-op. */
  @FunctionalInterface
  public interface TickSink {
    void accept(TickSnapshot snapshot);
  }

  private ValidationHarness() {}

  public static ValidationResult run(
      RobotContainer container,
      Command auto,
      Pose2d start,
      Pose2d intendedEnd,
      double timeoutS,
      Shove shove,
      double visionHz) {
    return run(container, auto, start, intendedEnd, timeoutS, shove, visionHz, snapshot -> {});
  }

  /** runs the scenario with a post-step observation sink for evaluation measurements. */
  public static ValidationResult run(
      RobotContainer container,
      Command auto,
      Pose2d start,
      Pose2d intendedEnd,
      double timeoutS,
      Shove shove,
      double visionHz,
      TickSink tickSink) {
    if (tickSink == null) {
      throw new IllegalArgumentException("tickSink is required");
    }

    // settle phase
    // seed the physics body and estimator at the scenario start, then tick the
    // sim for SETTLE_TICKS cycles with the robot disabled so the physical plant
    // relaxes to rest before measurement begins. Cross-scenario isolation is already
    // handled by per-class JVM forking (forkEvery=1 -> fresh maple-sim drivetrain per
    // scenario); this disabled settle is a belt-and-suspenders relax phase. The auto's
    // own resetOdometry re-anchors the estimator to the start pose on initialize().
    // no align-creep or gyro-reset is needed; the steer loop is stable from rest (see
    // ModuleIOTalonFXSim / PhoenixUtil sim-gain notes), so the modules home cleanly on
    // the first segment.
    container.driveSimulation().simulation.setSimulationWorldPose(start);
    container.drive().setPose(start);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    for (int s = 0; s < SETTLE_TICKS; s++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      // step the sim exactly as the measurement loop does (container.updateSimulation),
      // not raw SimulatedArena.simulationPeriodic(), so the settle dynamics mirror the
      // run dynamics (same logging + any container-side sim hooks) and the post-settle
      // state the auto starts from is the same the measured loop would produce.
      container.updateSimulation();
      SimHooks.stepTiming(TICK_S);
    }

    StructArraySubscriber<Pose2d> plannedPath =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct)
            .subscribe(new Pose2d[0]);

    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().schedule(auto);

    Random visionRng = new Random(1234);
    int visionPeriodTicks =
        visionHz > 0 ? Math.max(1, (int) Math.round(1.0 / (visionHz * TICK_S))) : 0;

    double maxTracking = 0.0;
    double maxDrift = 0.0;
    double t = 0.0;
    boolean shoved = false;
    boolean completed = false;

    int ticks = (int) (timeoutS / TICK_S);
    for (int i = 0; i < ticks; i++) {
      long totalStartNs = System.nanoTime();
      VirtualSubsystem.periodicAll();
      long controllerStartNs = System.nanoTime();
      CommandScheduler.getInstance().run();
      long controllerNs = System.nanoTime() - controllerStartNs;
      container.updateSimulation();
      SimHooks.stepTiming(TICK_S);
      t += TICK_S;

      Pose2d truth = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
      Pose2d estimated = RobotState.getInstance().getEstimatedPose();
      maxDrift = Math.max(maxDrift, truth.getTranslation().getDistance(estimated.getTranslation()));

      Pose2d[] plan = plannedPath.get();
      if (plan.length > 1) {
        maxTracking = Math.max(maxTracking, distanceToPath(truth, plan));
      }

      long acquisitionTimeNs = Math.round(Timer.getFPGATimestamp() * 1_000_000_000.0);
      long totalTickNs = System.nanoTime() - totalStartNs;
      tickSink.accept(
          new TickSnapshot(
              i,
              acquisitionTimeNs,
              t,
              truth,
              estimated,
              Arrays.asList(plan.clone()),
              container.trackingMonitor().snapshot(),
              container.driveSimulation().voltageSnapshots(),
              container.driveSimulation().plantConfig().busVoltageV(),
              controllerNs,
              totalTickNs));

      if (visionPeriodTicks > 0 && i % visionPeriodTicks == 0) {
        Pose2d measured =
            new Pose2d(
                truth.getX() + visionRng.nextGaussian() * VISION_SIGMA_XY_M,
                truth.getY() + visionRng.nextGaussian() * VISION_SIGMA_XY_M,
                truth
                    .getRotation()
                    .plus(
                        new edu.wpi.first.math.geometry.Rotation2d(
                            visionRng.nextGaussian() * VISION_SIGMA_THETA_RAD)));
        container
            .drive()
            .addVisionMeasurement(
                measured,
                // Timestamp is read pre-stepTiming, so it lags the truth sample by at most one
                // 20 ms tick, within normal camera latency and harmless to the completion gate.
                Timer.getFPGATimestamp(),
                VecBuilder.fill(
                    VISION_ESTIMATOR_STDDEV_XY_M,
                    VISION_ESTIMATOR_STDDEV_XY_M,
                    VISION_ESTIMATOR_STDDEV_THETA_RAD));
      }

      if (shove != null && !shoved && t >= shove.atTimeS()) {
        container
            .driveSimulation()
            .simulation
            .setSimulationWorldPose(
                new Pose2d(
                    truth.getX() + shove.dxM(), truth.getY() + shove.dyM(), truth.getRotation()));
        shoved = true;
      }

      if (!auto.isScheduled()) {
        completed = true;
        break;
      }
    }

    Pose2d truth = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
    double posErr = truth.getTranslation().getDistance(intendedEnd.getTranslation());
    double rotErr = Math.abs(truth.getRotation().minus(intendedEnd.getRotation()).getRadians());
    plannedPath.close();
    return new ValidationResult(maxTracking, maxDrift, posErr, rotErr, t, completed);
  }

  /** Min distance from {@code p} to the sampled planned-path poses (point sampling is enough). */
  private static double distanceToPath(Pose2d p, Pose2d[] path) {
    double best = Double.MAX_VALUE;
    for (Pose2d q : path) {
      best = Math.min(best, p.getTranslation().getDistance(q.getTranslation()));
    }
    return best;
  }
}
