// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.CorePose;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.SimPlantConfig;
import frc.robot.util.VirtualSubsystem;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Random;
import java.util.function.Supplier;
import org.dyn4j.geometry.Vector2;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/**
 * Tracking benchmark: Tempo's trajectory follower, PathPlannerLib's holonomic controller and a
 * ChoreoLib trajectory follower drive the same recorded trajectories on the same maple-sim
 * drivetrain.
 *
 * <p>Each route is planned once by Tempo and recorded against a perfect plant: the time-indexed
 * reference Tempo's runtime tracks, sampled every 5 ms, with each leg run to the end of its profile
 * and an aimed leg's heading taken from its aim. Every follower then tracks that one recording on
 * one clock, the time since its command started, and ends when the recording does: PathPlanner's
 * {@code PPHolonomicDriveController} and ChoreoLib's documented swerve controller with their
 * documented gains, and Tempo's {@code TrajectoryFollower} over the recorded states with no
 * planner, replanner or live aim around it ({@code tempo_test_sampled_follower_*_v1}).
 * PathPlanner's and Choreo's targets are built from the recording's own interpolation, not their
 * libraries' sample interpolators, so only the controllers differ. A fourth row, the full Tempo
 * route, runs the ordinary route command, which replans and starts each leg from where the robot
 * stands; it is scored against the same leg of the recording from the tick the route entered it.
 *
 * <p>Tracking is measured on the pose estimate, the frame every follower closes its loop in; the
 * final pose is also measured on maple-sim's ground truth. Cross-track error is the distance to the
 * recorded path. Position, along-track and heading error compare the estimate with the recording at
 * the follower's own time. Smoothness is scored on the module setpoints the drivetrain applies,
 * after its wheel-speed desaturation, as velocity vectors in the field frame.
 *
 * <p>One subclass per condition, each in its own JVM ({@code forkEvery = 1}), since the low-battery
 * plant is installed before the robot is built. Tagged {@code followerbench} and excluded from the
 * default test task: {@code ./gradlew test -Pfollowerbench --tests 'frc.robot.sim.FollowerBench*'}.
 * Results go to {@code build/follower-bench/}.
 */
@Tag("followerbench")
abstract class FollowerBench {
  static final double DT = 0.02;
  private static final double REF_DT = 0.005;
  private static final int SUBSAMPLES = (int) Math.round(DT / REF_DT);
  private static final double TAIL_S = 1.0;
  private static final double BUMP_S = 0.3;
  private static final double RECORD_TOL_M = 0.001;
  private static final double RECORD_TOL_RAD = 0.001;
  private static final double SETTLE_POS_M = 0.05;
  private static final double SETTLE_ROT_RAD = Math.toRadians(3.0);

  /** PathPlanner's documented holonomic gains, also this example's PathPlannerSetup. */
  private static final PIDConstants PP_TRANSLATION = new PIDConstants(5.0, 0.0, 0.0);

  private static final PIDConstants PP_ROTATION = new PIDConstants(5.0, 0.0, 0.0);

  /** ChoreoLib's documented swerve follower gains. */
  private static final double CHOREO_KP_XY = 10.0;

  private static final double CHOREO_KP_THETA = 7.5;

  enum Follower {
    TEMPO,
    PATHPLANNER,
    CHOREO,
    TEMPO_ROUTE
  }

  /**
   * Tempo's follower over recorded states, bound straight to the native library's test-only
   * exports.
   */
  interface SampledFollowerNative extends com.sun.jna.Library {
    SampledFollowerNative INSTANCE =
        com.sun.jna.Native.load("tempo_core", SampledFollowerNative.class);

    com.sun.jna.Pointer tempo_test_sampled_follower_new_v1(
        double[] states,
        int count,
        double[] gains,
        double latencyS,
        double maxVelocityMps,
        double maxAngularVelocityRadS);

    byte tempo_test_sampled_follower_tick_v1(
        com.sun.jna.Pointer handle,
        double xM,
        double yM,
        double headingRad,
        double nowS,
        double[] out);

    void tempo_test_sampled_follower_free_v1(com.sun.jna.Pointer handle);

    String tempo_last_error();
  }

  /** what the drivetrain and its sensors do to every follower alike. */
  record Condition(
      String name,
      int commandDelayTicks,
      double odometrySigmaM,
      double odometrySigmaRad,
      double bumpForceN,
      double busVoltageV,
      double visionHz) {}

  abstract Condition condition();

  /** One recorded reference: Tempo's plan for a route, sampled every {@link #REF_DT}. */
  static final class Reference {
    final double[] t;
    final double[] x;
    final double[] y;
    final double[] heading;
    final double[] vx;
    final double[] vy;
    final double[] omega;
    final int[] segment;
    final Pose2d start;
    final int jumps;

    Reference(List<double[]> rows, Pose2d start, int jumps) {
      int n = rows.size();
      t = new double[n];
      x = new double[n];
      y = new double[n];
      heading = new double[n];
      vx = new double[n];
      vy = new double[n];
      omega = new double[n];
      segment = new int[n];
      for (int i = 0; i < n; i++) {
        double[] r = rows.get(i);
        t[i] = r[0];
        x[i] = r[1];
        y[i] = r[2];
        segment[i] = (int) r[4];
        vx[i] = r[5];
        vy[i] = r[6];
        heading[i] = i == 0 ? r[3] : heading[i - 1] + MathUtil.angleModulus(r[3] - heading[i - 1]);
      }
      // the heading is interpolated between the profile's samples, so its rate comes from a
      // difference across one 20 ms loop rather than across one 5 ms step
      for (int i = 0; i < n; i++) {
        int lo = Math.max(0, i - SUBSAMPLES / 2);
        int hi = Math.min(n - 1, i + SUBSAMPLES / 2);
        double span = t[hi] - t[lo];
        omega[i] = span > 0 ? (heading[hi] - heading[lo]) / span : 0.0;
      }
      omega[0] = omega[n - 1] = 0.0;
      this.start = start;
      this.jumps = jumps;
    }

    /** reference time of the first sample of leg {@code leg}, or NaN when it has none. */
    double legStart(int leg) {
      for (int i = 0; i < t.length; i++) {
        if (segment[i] == leg) {
          return t[i];
        }
      }
      return Double.NaN;
    }

    /** reference time of the last sample of leg {@code leg}. */
    double legEnd(int leg) {
      double end = Double.NaN;
      for (int i = 0; i < t.length; i++) {
        if (segment[i] == leg) {
          end = t[i];
        }
      }
      return end;
    }

    double duration() {
      return t[t.length - 1];
    }

    /**
     * the recording at {@code time}, linearly interpolated: x, y, heading, vx, vy, omega. Every
     * follower's target and the scoring read this one function.
     */
    double[] at(double time) {
      if (time <= t[0]) {
        return new double[] {x[0], y[0], heading[0], vx[0], vy[0], omega[0]};
      }
      int n = t.length;
      // past its end the recording holds its last pose at rest
      if (time > t[n - 1]) {
        return new double[] {x[n - 1], y[n - 1], heading[n - 1], 0.0, 0.0, 0.0};
      }
      int i = (int) Math.floor(time / REF_DT);
      i = Math.max(0, Math.min(n - 2, i));
      while (i > 0 && t[i] > time) {
        i--;
      }
      while (i < n - 2 && t[i + 1] < time) {
        i++;
      }
      double a = (time - t[i]) / (t[i + 1] - t[i]);
      return new double[] {
        x[i] + a * (x[i + 1] - x[i]),
        y[i] + a * (y[i + 1] - y[i]),
        heading[i] + a * (heading[i + 1] - heading[i]),
        vx[i] + a * (vx[i + 1] - vx[i]),
        vy[i] + a * (vy[i + 1] - vy[i]),
        omega[i] + a * (omega[i + 1] - omega[i])
      };
    }

    /** distance from (px, py) to the recorded path and the tangent there. */
    double[] crossTrack(double px, double py) {
      double best = Double.MAX_VALUE;
      double tx = 1.0;
      double ty = 0.0;
      for (int i = 0; i + 1 < t.length; i++) {
        double ax = x[i];
        double ay = y[i];
        double dx = x[i + 1] - ax;
        double dy = y[i + 1] - ay;
        double len2 = dx * dx + dy * dy;
        double u = len2 > 1e-12 ? ((px - ax) * dx + (py - ay) * dy) / len2 : 0.0;
        u = Math.max(0.0, Math.min(1.0, u));
        double cx = ax + u * dx - px;
        double cy = ay + u * dy - py;
        double d = cx * cx + cy * cy;
        if (d < best) {
          best = d;
          if (len2 > 1e-12) {
            double len = Math.sqrt(len2);
            tx = dx / len;
            ty = dy / len;
          }
        }
      }
      return new double[] {Math.sqrt(best), tx, ty};
    }

    /** PathPlanner's target at {@code time}, built from {@link #at}. */
    PathPlannerTrajectoryState pathPlannerState(double time) {
      double[] r = at(time);
      PathPlannerTrajectoryState s = new PathPlannerTrajectoryState();
      s.timeSeconds = time;
      s.pose = new Pose2d(r[0], r[1], new Rotation2d(r[2]));
      s.fieldSpeeds = new ChassisSpeeds(r[3], r[4], r[5]);
      s.linearVelocity = Math.hypot(r[3], r[4]);
      s.heading = new Rotation2d(s.linearVelocity > 1e-6 ? Math.atan2(r[4], r[3]) : 0.0);
      s.feedforwards = DriveFeedforwards.zeros(4);
      return s;
    }

    /** Choreo's target at {@code time}, built from {@link #at}. */
    SwerveSample choreoSample(double time) {
      double[] r = at(time);
      return new SwerveSample(time, r[0], r[1], r[2], r[3], r[4], r[5], 0, 0, 0, null, null);
    }

    /** the recorded states as Tempo's sampled follower reads them, six values a state. */
    double[] states() {
      double[] out = new double[6 * t.length];
      for (int i = 0; i < t.length; i++) {
        out[6 * i] = t[i];
        out[6 * i + 1] = x[i];
        out[6 * i + 2] = y[i];
        out[6 * i + 3] = heading[i];
        out[6 * i + 4] = vx[i];
        out[6 * i + 5] = vy[i];
      }
      return out;
    }

    /**
     * every follower's target equals the recording at each recorded instant: the interpolation
     * returns each sample whole, PathPlanner's state and Choreo's sample carry it unchanged, and
     * Tempo's follower stores these same states, whose sampling returns a stored state whole
     */
    void assertTargetsMatch() {
      for (int i = 0; i < t.length; i++) {
        double[] r = at(t[i]);
        PathPlannerTrajectoryState pp = pathPlannerState(t[i]);
        SwerveSample ch = choreoSample(t[i]);
        double[] want = {x[i], y[i], vx[i], vy[i]};
        double[][] got = {
          {r[0], r[1], r[3], r[4]},
          {
            pp.pose.getX(),
            pp.pose.getY(),
            pp.fieldSpeeds.vxMetersPerSecond,
            pp.fieldSpeeds.vyMetersPerSecond
          },
          {ch.x, ch.y, ch.vx, ch.vy}
        };
        for (double[] g : got) {
          for (int k = 0; k < want.length; k++) {
            if (Math.abs(g[k] - want[k]) > 1e-9) {
              throw new IllegalStateException(
                  "a follower's target left the recording at sample "
                      + i
                      + ", t="
                      + t[i]
                      + ": "
                      + java.util.Arrays.toString(g)
                      + " against "
                      + java.util.Arrays.toString(want)
                      + (i > 0 ? ", previous t=" + t[i - 1] : ""));
            }
          }
        }
        if (Math.abs(MathUtil.angleModulus(pp.pose.getRotation().getRadians() - heading[i])) > 1e-9
            || Math.abs(MathUtil.angleModulus(ch.heading - heading[i])) > 1e-9) {
          throw new IllegalStateException("a follower's heading left the recording at t=" + t[i]);
        }
      }
    }
  }

  /** The pose and drive callbacks every follower is bound to, with the condition applied. */
  static final class BenchIO {
    private final Drive drive;
    private final Condition condition;
    private final ArrayDeque<ChassisSpeeds> queue = new ArrayDeque<>();
    private Random noise = new Random(1);
    private int noiseTick = -1;
    private double noiseX;
    private double noiseY;
    private double noiseTheta;
    private int tick;
    ChassisSpeeds latest = new ChassisSpeeds();

    BenchIO(Drive drive, Condition condition) {
      this.drive = drive;
      this.condition = condition;
    }

    void reset(long seed) {
      queue.clear();
      // the commands already in flight when a run starts: the robot stood still
      for (int i = 0; i < condition.commandDelayTicks(); i++) {
        queue.addLast(new ChassisSpeeds());
      }
      noise = new Random(seed);
      noiseTick = -1;
      tick = 0;
      latest = new ChassisSpeeds();
    }

    void beginTick(int index) {
      tick = index;
    }

    /** the pose the follower reads: the estimate plus this tick's measurement noise. */
    Pose2d pose() {
      Pose2d estimate = drive.getPose();
      // the first loop reads the pose the route just reset odometry to, as on a robot, where
      // the estimator holds the reset pose until the next measurement arrives
      if (tick == 0 || condition.odometrySigmaM() <= 0.0 && condition.odometrySigmaRad() <= 0.0) {
        return estimate;
      }
      if (noiseTick != tick) {
        noiseTick = tick;
        noiseX = noise.nextGaussian() * condition.odometrySigmaM();
        noiseY = noise.nextGaussian() * condition.odometrySigmaM();
        noiseTheta = noise.nextGaussian() * condition.odometrySigmaRad();
      }
      return new Pose2d(
          estimate.getX() + noiseX,
          estimate.getY() + noiseY,
          estimate.getRotation().plus(new Rotation2d(noiseTheta)));
    }

    void output(ChassisSpeeds speeds) {
      latest = speeds;
    }

    /** hands the drivetrain the command from {@code commandDelayTicks} loops ago. */
    void endTick() {
      queue.addLast(latest);
      drive.runVelocityRaw(queue.pollFirst());
    }
  }

  /** One run's per-tick record, scored after the run. */
  record Row(
      String route,
      Follower follower,
      double crossRms,
      double crossMax,
      double posRms,
      double posMax,
      double alongRms,
      double headRmsDeg,
      double headMaxDeg,
      double finalPos,
      double finalHeadDeg,
      double finalTruth,
      double driftMax,
      double settleS,
      double totalS,
      double refS,
      double maxCmdAccel,
      double rmsCmdJerk,
      int moduleViolations,
      boolean finished) {}

  private static RobotContainer container;
  private static Drive drive;
  private static BenchIO io;
  private static final PIDController CHOREO_X = new PIDController(CHOREO_KP_XY, 0, 0);
  private static final PIDController CHOREO_Y = new PIDController(CHOREO_KP_XY, 0, 0);
  private static final PIDController CHOREO_THETA = new PIDController(CHOREO_KP_THETA, 0, 0);
  private static double moduleSpeedChangeLimit;
  private static double moduleGripLimit;

  @Test
  void bench() throws IOException {
    Condition condition = condition();
    if (condition.busVoltageV() < 12.0) {
      SimPlantConfig defaults = SimPlantConfig.defaults();
      SimPlantConfig.installForEvaluation(
          new SimPlantConfig(
              condition.busVoltageV(),
              defaults.massKg(),
              defaults.inertiaKgM2(),
              defaults.payloadKg()));
    }
    container = SimRobot.get();
    drive = container.drive();
    SimHooks.pauseTiming();
    CommandScheduler.getInstance().removeDefaultCommand(drive);
    io = new BenchIO(drive, condition);
    com.tempo.wpi.Setlist.configure(drive, io::pose, drive::setPose, io::output);
    CHOREO_THETA.enableContinuousInput(-Math.PI, Math.PI);
    // a module's ceilings: its wheel speed changes on drive torque, the sim's 60 A current limit
    // on one Kraken X60 through the reduction against a quarter of the robot's mass; its
    // velocity turns on tire grip, maple-sim's wheel friction coefficient
    DCMotor kraken = DCMotor.getKrakenX60(1);
    double moduleForce =
        kraken.KtNMPerAmp
            * 60.0
            * TunerConstants.FrontLeft.DriveMotorGearRatio
            / TunerConstants.FrontLeft.WheelRadius;
    double quarterMass = SimPlantConfig.current().massKg() / 4.0;
    moduleGripLimit = org.ironmaple.simulation.drivesims.COTS.WHEELS.VEX_GRIP_V2.cof * 9.81;
    moduleSpeedChangeLimit = Math.min(moduleForce / quarterMass, moduleGripLimit);

    String only = System.getProperty("followerbench.routes", System.getenv("FOLLOWERBENCH_ROUTES"));
    List<Row> rows = new ArrayList<>();
    Path out = Path.of("build", "follower-bench");
    Files.createDirectories(out);
    for (Map.Entry<String, Supplier<Composer>> entry : BenchRoutes.all().entrySet()) {
      String name = entry.getKey();
      if (only != null && !only.isBlank() && !List.of(only.split(",")).contains(name)) {
        continue;
      }
      usePack(BenchRoutes.onExamplePack(name));
      Reference ref;
      try {
        ref = recordAgreed(name, entry.getValue());
        ref.assertTargetsMatch();
        if (System.getenv("FOLLOWERBENCH_TRACE") != null) {
          try (PrintWriter w =
              new PrintWriter(
                  Files.newBufferedWriter(
                      out.resolve("ref-" + name.replaceAll("[^A-Za-z0-9-]", "_") + ".csv")))) {
            w.println("t,x,y,heading,vx,vy,omega");
            for (int i = 0; i < ref.t.length; i++) {
              w.printf(
                  Locale.ROOT,
                  "%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f%n",
                  ref.t[i],
                  ref.x[i],
                  ref.y[i],
                  ref.heading[i],
                  ref.vx[i],
                  ref.vy[i],
                  ref.omega[i]);
            }
          }
        }
      } catch (RuntimeException e) {
        System.out.println("[followerbench] " + name + ": not planned: " + e.getMessage());
        continue;
      }
      for (Follower follower : Follower.values()) {
        rows.add(run(name, entry.getValue(), ref, follower, condition, out));
      }
    }
    report(condition, rows, out);
  }

  /**
   * this example's Tempo configuration with the drive module described as the simulation builds it:
   * one non-FOC Kraken X60 at the sim's 60 A drive current limit, maple-sim's wheel grip and the
   * plant's mass. Planning against the robot's real 100 A slip current would ask this plant for
   * acceleration it cannot produce, and every follower would trail the same infeasible profile.
   *
   * <p>The plant is weaker than those motors: maple-sim damps the chassis's velocity at 1.4 per
   * second ({@code SwerveDriveSimulation}), a drag no motor, gearing or current limit states. Held
   * at 12 V it leaves rest at 7.0 m/s^2 where 60 A through this reduction gives 10.0, and settles
   * at 4.13 m/s where {@code kSpeedAt12Volts} states 4.82 (measured 2026-11-13). The plan takes the
   * plant's translation limits as {@code TempoCalibration.all()} measured them on it over 6 m of
   * floor, with the top speed from the 12 V step in place of the one that run extrapolated.
   */
  static com.tempo.config.TempoConfig planForPlant() {
    com.tempo.config.TempoConfig config =
        new com.tempo.config.TempoConfig()
            .withModule(
                new com.tempo.config.ModuleConfigs()
                    .wheelRadius(TunerConstants.FrontLeft.WheelRadius)
                    .topSpeed(TunerConstants.kSpeedAt12Volts)
                    .cof(org.ironmaple.simulation.drivesims.COTS.WHEELS.VEX_GRIP_V2.cof)
                    .motor(DCMotor.getKrakenX60(1))
                    .ratio(TunerConstants.FrontLeft.DriveMotorGearRatio)
                    .statorCurrentLimit(60.0))
            .withMass(edu.wpi.first.units.Units.Kilograms.of(SimPlantConfig.defaults().massKg()))
            .withModuleOffsets(Drive.getModuleTranslations())
            .withLimits(
                new com.tempo.config.LimitsConfigs()
                    .maxAngularVelocity(edu.wpi.first.units.Units.RadiansPerSecond.of(2.5)))
            .withFrame(0.7, 0.7)
            .withBumpers(new com.tempo.config.BumperConfigs().thickness(0.09))
            .withReplanning(new com.tempo.config.ReplanningConfigs().openingFirst(true))
            .withMeasured(plantLimits());
    // FOLLOWERBENCH_GAINS="kpXy,kdXy,kpTheta,kdTheta" and FOLLOWERBENCH_LATENCY_MS run Tempo with
    // other gains or another feedforward lead, for tuning; unset, Tempo runs a stated 20 ms.
    // FOLLOWERBENCH_LATENCY_MS=estimate states none, so the route starts on Tempo's estimate
    // and leads by the lag it measures
    String gains = System.getenv("FOLLOWERBENCH_GAINS");
    String latency = System.getenv("FOLLOWERBENCH_LATENCY_MS");
    if (latency == null || latency.isBlank()) {
      config.withLag(edu.wpi.first.units.Units.Milliseconds.of(20));
    } else if (!latency.equals("estimate")) {
      config.withLag(edu.wpi.first.units.Units.Milliseconds.of(Double.parseDouble(latency)));
    }
    if (gains != null && !gains.isBlank()) {
      String[] g = gains.split(",");
      config.withPID(
          new com.tempo.PIDConstants(Double.parseDouble(g[0]), 0.0, Double.parseDouble(g[1])),
          new com.tempo.PIDConstants(Double.parseDouble(g[2]), 0.0, Double.parseDouble(g[3])));
    }
    return config;
  }

  /** the simulated plant's measured translation limits ({@link #planForPlant()}). */
  private static com.tempo.config.MeasuredConfigs plantLimits() {
    return new com.tempo.config.MeasuredConfigs()
        .maxVelocity(4.13)
        .maxAcceleration(6.358)
        .accelerationAt(1.407, 6.358)
        .accelerationAt(1.790, 5.886)
        .accelerationAt(2.216, 5.418)
        .accelerationAt(2.629, 4.944)
        .accelerationAt(3.008, 4.489)
        .accelerationAt(3.449, 2.167)
        .accelerationAt(3.866, 0.919)
        .accelerationAt(4.13, 0.0)
        .maxDeceleration(19.646);
  }

  private static Boolean examplePack;

  /**
   * installs the pack a route was laid out on: this example's own field for its routines, the
   * bundled pack for the hardware bench's match and rotating autos
   */
  private static void usePack(boolean example) {
    if (examplePack != null && examplePack == example) {
      return;
    }
    examplePack = example;
    Tempo.useGamePackForTesting(
        example ? SimField.pack() : com.tempo.GamePack.bundled(com.tempo.GamePacks.REBUILT_2026));
    Tempo.configure(planForPlant());
  }

  /**
   * drops the lag the routes before this one measured, so every recording and every run starts on
   * the configured latency and one route's result does not depend on which routes ran before it
   */
  private static void forgetMeasuredLag() {
    com.tempo.internal.TempoNative.INSTANCE.tempo_measured_lag_forget_v1();
  }

  /**
   * the recording two of up to three recordings of {@code route} agree on, in sample count and end
   * point. A recording made late in a long run of routes can differ from the rest: on 2026-10-10
   * one of 18 Full Sweep Out recordings came out 3 s longer and ending 6.4 m from the others, which
   * scores every follower of that route against an end none of them was driven to.
   */
  static Reference recordAgreed(String name, Supplier<Composer> route) {
    List<Reference> made = new ArrayList<>();
    for (int attempt = 0; attempt < 3; attempt++) {
      Reference next = record(name, route.get());
      for (Reference other : made) {
        if (sameRecording(next, other)) {
          if (made.size() > 1) {
            System.out.println("[followerbench] " + name + ": recordings disagreed; kept the pair");
          }
          return next;
        }
      }
      made.add(next);
    }
    throw new IllegalStateException("no two recordings agreed");
  }

  private static boolean sameRecording(Reference a, Reference b) {
    int n = a.t.length;
    return n == b.t.length
        && Math.abs(a.x[n - 1] - b.x[n - 1]) < 1e-6
        && Math.abs(a.y[n - 1] - b.y[n - 1]) < 1e-6;
  }

  /**
   * plans {@code route} and records the reference Tempo's runtime tracks, with the robot placed on
   * that reference every loop, so the recording is the plan alone and no follower's error enters
   * it. A leg arrives when its reference has come to rest at the leg's target. A leg that aims at a
   * point takes its reference heading from the aim ({@link BenchRoutes#aimPoint}): the host
   * computes that heading each loop, and the runtime's time-indexed reference does not carry it.
   */
  static Reference record(String name, Composer route) {
    forgetMeasuredLag();
    TempoAuto auto = ComposerAccess.newReplayRuntime(route);
    AutoCoordination coordination = auto.coordination();
    CorePose start = coordination.authoredStartPose();
    CorePose pose = start;
    List<double[]> rows = new ArrayList<>();
    int jumps = 0;
    double t = 0.0;
    try {
      while (t <= 60.0 && !auto.isComplete(t)) {
        coordination.tick(pose, t);
        TempoAuto.Phase phase = auto.phase();
        int segment = coordination.currentSegment();
        Translation2d aim = BenchRoutes.aimPoint(name, segment);
        if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
          coordination.drainPendingBlockingCommands();
          coordination.notifyBlockingDone(t);
        } else if (phase == TempoAuto.Phase.DRIVING) {
          CorePose now = coordination.expectedPose(t);
          CorePose later = coordination.expectedPose(t + DT);
          boolean atRest =
              now != null
                  && later != null
                  && Math.hypot(now.xM() - later.xM(), now.yM() - later.yM()) < 1e-6
                  && Math.abs(MathUtil.angleModulus(now.headingRad() - later.headingRad())) < 1e-6;
          if (atRest
              && coordination.arrivedByTolerance(
                  pose, RECORD_TOL_M, aim != null ? Math.PI : RECORD_TOL_RAD)) {
            coordination.notifySegmentArrivedByTolerance(t);
          }
        }
        coordination.drainPendingScheduleCommands();
        for (int k = 0; k < SUBSAMPLES; k++) {
          CorePose expected = coordination.expectedPose(t + k * REF_DT);
          double[] velocity = referenceVelocity(auto, t + k * REF_DT);
          if (expected == null || velocity == null) {
            continue;
          }
          if (!rows.isEmpty()) {
            double[] last = rows.get(rows.size() - 1);
            if (Math.hypot(expected.xM() - last[1], expected.yM() - last[2]) > 0.05) {
              jumps++;
            }
          }
          rows.add(
              new double[] {
                t + k * REF_DT,
                expected.xM(),
                expected.yM(),
                headingOn(expected, aim),
                segment,
                velocity[0],
                velocity[1]
              });
        }
        t += DT;
        CorePose next = coordination.expectedPose(t);
        if (next != null) {
          pose = new CorePose(next.xM(), next.yM(), headingOn(next, aim));
        }
      }
    } finally {
      auto.close();
    }
    if (rows.size() < 2) {
      throw new IllegalStateException("no reference recorded");
    }
    // the reference starts at the route's own clock origin
    double t0 = rows.get(0)[0];
    for (double[] r : rows) {
      r[0] -= t0;
    }
    return new Reference(
        rows, new Pose2d(start.xM(), start.yM(), new Rotation2d(start.headingRad())), jumps);
  }

  /**
   * the reference's field velocity at {@code timeS}, read from the runtime's target state: the
   * profile's own velocity, which a difference of the reference's positions only approximates (they
   * are interpolated between samples apart from it)
   */
  private static double[] referenceVelocity(TempoAuto auto, double timeS) {
    try {
      java.lang.reflect.Field runtimeField = TempoAuto.class.getDeclaredField("nativeRt");
      runtimeField.setAccessible(true);
      Object runtime = runtimeField.get(auto);
      if (runtime == null) {
        return null;
      }
      java.lang.reflect.Field pointerField = runtime.getClass().getDeclaredField("ptr");
      pointerField.setAccessible(true);
      double[] out = new double[5];
      if (com.tempo.internal.TempoNativeFast.tempo_auto_target_state(
              (com.sun.jna.Pointer) pointerField.get(runtime), timeS, out)
          == 0) {
        return null;
      }
      return new double[] {out[3], out[4]};
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException("the runtime's target state is not reachable", e);
    }
  }

  /** the reference heading at {@code pose}: the profile's, or toward the leg's aim point. */
  private static double headingOn(CorePose pose, Translation2d aim) {
    if (aim == null) {
      return pose.headingRad();
    }
    return Math.atan2(aim.getY() - pose.yM(), aim.getX() - pose.xM());
  }

  private static void choreoFollow(SwerveSample sample) {
    Pose2d pose = io.pose();
    ChassisSpeeds speeds =
        new ChassisSpeeds(
            sample.vx + CHOREO_X.calculate(pose.getX(), sample.x),
            sample.vy + CHOREO_Y.calculate(pose.getY(), sample.y),
            sample.omega + CHOREO_THETA.calculate(pose.getRotation().getRadians(), sample.heading));
    io.output(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, pose.getRotation()));
  }

  /**
   * one follower over the recording, on the clock every follower shares: the time since this
   * command started. PathPlanner's controller and Choreo's documented controller read targets built
   * from {@link Reference#at}; Tempo's follower holds the recorded states and samples them itself.
   * Each ends when the recording does.
   */
  static final class RecordedFollow extends Command {
    private final Follower follower;
    private final Reference ref;
    private final PPHolonomicDriveController controller =
        new PPHolonomicDriveController(PP_TRANSLATION, PP_ROTATION);
    private final Timer timer = new Timer();
    private final double[] out = new double[3];
    private com.sun.jna.Pointer tempo;

    RecordedFollow(Follower follower, Reference ref) {
      this.follower = follower;
      this.ref = ref;
      addRequirements(drive);
    }

    @Override
    public void initialize() {
      switch (follower) {
        case PATHPLANNER -> controller.reset(io.pose(), drive.getChassisSpeeds());
        case CHOREO -> {
          CHOREO_X.reset();
          CHOREO_Y.reset();
          CHOREO_THETA.reset();
        }
        case TEMPO -> {
          com.tempo.config.TempoConfig config = Tempo.config();
          com.tempo.FollowerGains g = config.gains();
          double[] gains = {g.kpXy(), g.kiXy(), g.kdXy(), g.kpTheta(), g.kiTheta(), g.kdTheta()};
          double[] states = ref.states();
          tempo =
              SampledFollowerNative.INSTANCE.tempo_test_sampled_follower_new_v1(
                  states,
                  states.length / 6,
                  gains,
                  config.followerLatencyS(),
                  config.constraints().maxVelocityMps(),
                  config.maxAngularVelocityRadps());
          if (tempo == null) {
            throw new IllegalStateException(
                "Tempo's follower refused the recording: "
                    + SampledFollowerNative.INSTANCE.tempo_last_error());
          }
        }
        default -> throw new IllegalStateException(follower + " runs its own command");
      }
      timer.reset();
      timer.start();
    }

    @Override
    public void execute() {
      double t = timer.get();
      Pose2d pose = io.pose();
      switch (follower) {
        case PATHPLANNER ->
            io.output(controller.calculateRobotRelativeSpeeds(pose, ref.pathPlannerState(t)));
        case CHOREO -> choreoFollow(ref.choreoSample(t));
        default -> {
          byte ticked =
              SampledFollowerNative.INSTANCE.tempo_test_sampled_follower_tick_v1(
                  tempo, pose.getX(), pose.getY(), pose.getRotation().getRadians(), t, out);
          if (ticked != 1) {
            // out still holds the last tick's command; sending it again would score a follower
            // that no longer ran
            throw new IllegalStateException(
                "Tempo's follower failed a tick at "
                    + t
                    + " s: "
                    + SampledFollowerNative.INSTANCE.tempo_last_error());
          }
          io.output(new ChassisSpeeds(out[0], out[1], out[2]));
        }
      }
    }

    @Override
    public boolean isFinished() {
      return timer.hasElapsed(ref.duration());
    }

    @Override
    public void end(boolean interrupted) {
      timer.stop();
      if (tempo != null) {
        SampledFollowerNative.INSTANCE.tempo_test_sampled_follower_free_v1(tempo);
        tempo = null;
      }
      if (!interrupted) {
        io.output(new ChassisSpeeds());
      }
    }
  }

  private static void step() {
    VirtualSubsystem.periodicAll();
    CommandScheduler.getInstance().run();
    io.endTick();
    container.updateSimulation();
    SimHooks.stepTiming(DT);
  }

  /**
   * brings the drivetrain to rest at {@code start} with every module pointing forward, reached the
   * same way every time: maple-sim keeps module state across runs, and its steer friction leaves a
   * few degrees of deadband, so each module first turns to zero, then a little past, then back to
   * zero from that side.
   */
  private static void settle(Pose2d start) {
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive.setPose(start);
    io.reset(0);
    ChassisSpeeds creep = new ChassisSpeeds(0.01 * Math.cos(-0.6), 0.01 * Math.sin(-0.6), 0.0);
    for (int i = 0; i < 75; i++) {
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      if (i >= 25 && i < 45) {
        drive.runVelocityRaw(creep);
      } else {
        drive.runCharacterization(0.0);
      }
      container.updateSimulation();
      SimHooks.stepTiming(DT);
      if (i == 45) {
        drive.setPose(start);
      }
    }
    drive.setPose(start);
  }

  private static Row run(
      String name,
      Supplier<Composer> route,
      Reference ref,
      Follower follower,
      Condition condition,
      Path out)
      throws IOException {
    settle(ref.start);
    forgetMeasuredLag();
    Command command =
        follower == Follower.TEMPO_ROUTE
            ? route.get().command()
            : new RecordedFollow(follower, ref);
    io.reset(name.hashCode() * 31L + 7L);
    IntegerSubscriber segmentTopic =
        NetworkTableInstance.getDefault().getIntegerTopic("Tempo/CurrentSegment").subscribe(-1);
    IntegerSubscriber replanTopic =
        NetworkTableInstance.getDefault().getIntegerTopic("Tempo/Replans").subscribe(0);
    long replans = 0;
    int tempoLeg = -1;
    double tempoLegStart = 0.0;
    CommandScheduler.getInstance().schedule(command);

    double bumpAt = 0.5 * ref.duration();
    Random vision = new Random(name.hashCode() * 17L + 3L);
    int maxTicks = (int) Math.ceil((ref.duration() + 12.0) / DT);
    double finishS = Double.NaN;
    List<double[]> ticks = new ArrayList<>();
    double[] lastModule = null;
    double[] lastModuleAccel = null;
    double maxCmdAccel = 0.0;
    double jerkSq = 0.0;
    int jerkN = 0;
    int moduleViolations = 0;
    PrintWriter trace = null;
    if (System.getenv("FOLLOWERBENCH_TRACE") != null) {
      trace =
          new PrintWriter(
              Files.newBufferedWriter(
                  out.resolve(
                      (condition.name() + "-" + name + "-" + follower)
                              .replaceAll("[^A-Za-z0-9-]", "_")
                          + ".csv")));
      trace.println("t,x,y,th,rx,ry,rth,cvx,cvy,comega,est_x,est_y");
    }
    for (int i = 0; i < maxTicks; i++) {
      double t = i * DT;
      Pose2d truth = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
      io.beginTick(i);
      VirtualSubsystem.periodicAll();
      CommandScheduler.getInstance().run();
      // the follower's own frame: the pose estimate this loop's followers read, before the
      // condition's measurement noise
      Pose2d estimate = drive.getPose();
      if (Double.isNaN(finishS) && !command.isScheduled()) {
        finishS = t;
        io.output(new ChassisSpeeds());
      }
      boolean running = Double.isNaN(finishS);
      // the reference this follower tracks at this tick
      double[] reference;
      if (follower == Follower.TEMPO_ROUTE) {
        // the full route holds a leg until the robot arrives, so its clock runs per leg: each leg
        // is scored against the same leg of the recording, from the tick the route entered it
        replans = Math.max(replans, replanTopic.get());
        int leg = (int) segmentTopic.get();
        if (leg != tempoLeg) {
          tempoLeg = leg;
          tempoLegStart = t;
        }
        double legStart = ref.legStart(leg);
        double refTime =
            Double.isNaN(legStart) ? t : Math.min(ref.legEnd(leg), legStart + (t - tempoLegStart));
        reference = ref.at(refTime);
      } else {
        reference = ref.at(t);
      }
      ChassisSpeeds cmd = io.latest;
      ticks.add(
          new double[] {
            t,
            estimate.getX(),
            estimate.getY(),
            estimate.getRotation().getRadians(),
            reference[0],
            reference[1],
            reference[2],
            running ? 1.0 : 0.0,
            truth.getX(),
            truth.getY()
          });
      if (trace != null) {
        Pose2d est = drive.getPose();
        trace.printf(
            Locale.ROOT,
            "%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f%n",
            t,
            truth.getX(),
            truth.getY(),
            truth.getRotation().getRadians(),
            reference[0],
            reference[1],
            reference[2],
            cmd.vxMetersPerSecond,
            cmd.vyMetersPerSecond,
            cmd.omegaRadiansPerSecond,
            est.getX(),
            est.getY());
      }
      io.endTick();
      // smoothness at the wheels: each module's setpoint as the drivetrain applies it, after its
      // wheel-speed desaturation, as a velocity vector in the field frame, differenced loop to
      // loop. The field frame carries the turn of the robot under a module (omega x v), which a
      // robot-frame difference leaves out.
      SwerveModuleState[] applied = drive.getCommandedModuleStates();
      double heading = truth.getRotation().getRadians();
      double[] moduleNow = new double[8];
      for (int m = 0; m < 4; m++) {
        double angle = applied[m].angle.getRadians() + heading;
        moduleNow[2 * m] = applied[m].speedMetersPerSecond * Math.cos(angle);
        moduleNow[2 * m + 1] = applied[m].speedMetersPerSecond * Math.sin(angle);
      }
      if (running && lastModule != null) {
        boolean violated = false;
        double[] accel = new double[8];
        for (int m = 0; m < 4; m++) {
          accel[2 * m] = (moduleNow[2 * m] - lastModule[2 * m]) / DT;
          accel[2 * m + 1] = (moduleNow[2 * m + 1] - lastModule[2 * m + 1]) / DT;
          double a = Math.hypot(accel[2 * m], accel[2 * m + 1]);
          maxCmdAccel = Math.max(maxCmdAccel, a);
          double speedChange =
              Math.abs(
                      Math.hypot(moduleNow[2 * m], moduleNow[2 * m + 1])
                          - Math.hypot(lastModule[2 * m], lastModule[2 * m + 1]))
                  / DT;
          violated |= speedChange > moduleSpeedChangeLimit * 1.0001 || a > moduleGripLimit * 1.0001;
          if (lastModuleAccel != null) {
            double jx = (accel[2 * m] - lastModuleAccel[2 * m]) / DT;
            double jy = (accel[2 * m + 1] - lastModuleAccel[2 * m + 1]) / DT;
            jerkSq += jx * jx + jy * jy;
            jerkN++;
          }
        }
        if (violated) {
          moduleViolations++;
        }
        lastModuleAccel = accel;
      }
      lastModule = moduleNow;
      container.updateSimulation();
      SimHooks.stepTiming(DT);
      // a pose camera: ground truth with 2 cm and 0.6 degree noise, weighted as the sim
      // scenarios weight it, so the estimate sees what the wheels cannot
      if (condition.visionHz() > 0.0
          && i % Math.max(1, (int) Math.round(1.0 / (condition.visionHz() * DT))) == 0) {
        Pose2d now = container.driveSimulation().simulation.getSimulatedDriveTrainPose();
        drive.addVisionMeasurement(
            new Pose2d(
                now.getX() + vision.nextGaussian() * 0.02,
                now.getY() + vision.nextGaussian() * 0.02,
                now.getRotation().plus(new Rotation2d(vision.nextGaussian() * 0.01))),
            Timer.getFPGATimestamp(),
            edu.wpi.first.math.VecBuilder.fill(0.1, 0.1, 0.1));
      }
      // the hit: a sideways push across the reference's direction of travel, held for
      // BUMP_S, delivered as one impulse per loop
      if (condition.bumpForceN() > 0.0 && t + DT >= bumpAt && t + DT < bumpAt + BUMP_S) {
        double[] r = ref.at(bumpAt);
        double speed = Math.hypot(r[3], r[4]);
        double nx = speed > 1e-3 ? -r[4] / speed : 0.0;
        double ny = speed > 1e-3 ? r[3] / speed : 1.0;
        double impulse = condition.bumpForceN() * DT;
        container
            .driveSimulation()
            .simulation
            .applyImpulse(new Vector2(nx * impulse, ny * impulse));
      }
      if (!Double.isNaN(finishS) && t >= finishS + TAIL_S) {
        break;
      }
    }
    if (trace != null) {
      trace.close();
    }
    segmentTopic.close();
    replanTopic.close();
    CommandScheduler.getInstance().cancelAll();
    io.output(new ChassisSpeeds());
    boolean finished = !Double.isNaN(finishS);
    if (!finished) {
      finishS = ticks.size() * DT;
    }

    double crossSq = 0;
    double crossMax = 0;
    double posSq = 0;
    double posMax = 0;
    double alongSq = 0;
    double headSq = 0;
    double headMax = 0;
    int n = 0;
    for (double[] k : ticks) {
      if (k[7] < 0.5) {
        continue;
      }
      double[] ct = ref.crossTrack(k[1], k[2]);
      crossSq += ct[0] * ct[0];
      crossMax = Math.max(crossMax, ct[0]);
      double ex = k[1] - k[4];
      double ey = k[2] - k[5];
      double pos = Math.hypot(ex, ey);
      posSq += pos * pos;
      posMax = Math.max(posMax, pos);
      double[] rt = ref.crossTrack(k[4], k[5]);
      double along = ex * rt[1] + ey * rt[2];
      alongSq += along * along;
      double he = Math.abs(MathUtil.angleModulus(k[3] - k[6]));
      headSq += he * he;
      headMax = Math.max(headMax, he);
      n++;
    }
    n = Math.max(n, 1);
    int last = ref.t.length - 1;
    double endX = ref.x[last];
    double endY = ref.y[last];
    double endTh = ref.heading[last];
    double[] fin = ticks.get(ticks.size() - 1);
    double finalPos = Math.hypot(fin[1] - endX, fin[2] - endY);
    double finalHead = Math.abs(MathUtil.angleModulus(fin[3] - endTh));
    double finalTruth = Math.hypot(fin[8] - endX, fin[9] - endY);
    double drift = 0.0;
    for (double[] k : ticks) {
      drift = Math.max(drift, Math.hypot(k[8] - k[1], k[9] - k[2]));
    }
    // settle: the first instant after which the robot stays within tolerance of the end pose
    double settleAt = Double.NaN;
    for (int i = ticks.size() - 1; i >= 0; i--) {
      double[] k = ticks.get(i);
      boolean inside =
          Math.hypot(k[1] - endX, k[2] - endY) <= SETTLE_POS_M
              && Math.abs(MathUtil.angleModulus(k[3] - endTh)) <= SETTLE_ROT_RAD;
      if (!inside) {
        break;
      }
      settleAt = k[0];
    }
    double settleS = Double.isNaN(settleAt) ? Double.NaN : settleAt - ref.duration();
    Row row =
        new Row(
            name,
            follower,
            Math.sqrt(crossSq / n),
            crossMax,
            Math.sqrt(posSq / n),
            posMax,
            Math.sqrt(alongSq / n),
            Math.toDegrees(Math.sqrt(headSq / n)),
            Math.toDegrees(headMax),
            finalPos,
            Math.toDegrees(finalHead),
            finalTruth,
            drift,
            settleS,
            finishS,
            ref.duration(),
            maxCmdAccel,
            jerkN > 0 ? Math.sqrt(jerkSq / jerkN) : 0.0,
            moduleViolations,
            finished);
    System.out.printf(
        Locale.ROOT,
        "[followerbench] %-6s %-17s %-11s ct %.3f/%.3f pos %.3f/%.3f hd %.1f/%.1f fin %.3f %.1f"
            + " settle %s total %.2f (ref %.2f, jumps %d, replans %d)%n",
        condition.name(),
        name,
        follower,
        row.crossRms,
        row.crossMax,
        row.posRms,
        row.posMax,
        row.headRmsDeg,
        row.headMaxDeg,
        row.finalPos,
        row.finalHeadDeg,
        Double.isNaN(settleS) ? "never" : String.format(Locale.ROOT, "%.2f", settleS),
        row.totalS,
        ref.duration(),
        ref.jumps,
        replans);
    return row;
  }

  private static void report(Condition condition, List<Row> rows, Path out) throws IOException {
    try (PrintWriter csv =
        new PrintWriter(Files.newBufferedWriter(out.resolve(condition.name() + ".csv")))) {
      csv.println(
          "condition,route,follower,cross_rms_m,cross_max_m,pos_rms_m,pos_max_m,along_rms_m,"
              + "head_rms_deg,head_max_deg,final_pos_m,final_head_deg,final_truth_m,drift_max_m,"
              + "settle_s,total_s,ref_s,max_module_accel_mps2,rms_module_jerk_mps3,module_limit_ticks,"
              + "finished");
      for (Row r : rows) {
        csv.printf(
            Locale.ROOT,
            "%s,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.5f,%.3f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,"
                + "%.2f,%d,%s%n",
            condition.name(),
            r.route,
            r.follower,
            r.crossRms,
            r.crossMax,
            r.posRms,
            r.posMax,
            r.alongRms,
            r.headRmsDeg,
            r.headMaxDeg,
            r.finalPos,
            r.finalHeadDeg,
            r.finalTruth,
            r.driftMax,
            r.settleS,
            r.totalS,
            r.refS,
            r.maxCmdAccel,
            r.rmsCmdJerk,
            r.moduleViolations,
            r.finished);
      }
    }
    Map<Follower, List<Row>> by = new LinkedHashMap<>();
    for (Row r : rows) {
      if (!BenchRoutes.SUMMARY_EXCLUDED.contains(r.route)) {
        by.computeIfAbsent(r.follower, k -> new ArrayList<>()).add(r);
      }
    }
    StringBuilder md = new StringBuilder();
    md.append("Condition: ")
        .append(condition.name())
        .append(" (means over routes; summary leaves out ")
        .append(String.join(", ", BenchRoutes.SUMMARY_EXCLUDED))
        .append(")\n\n");
    md.append(
        "| Follower | cross RMS cm | cross max cm | pos RMS cm | along RMS cm | head RMS deg |"
            + " head max deg | final cm | final deg | final truth cm | settled | total s |"
            + " max module accel | module jerk RMS | module-limit ticks |\n");
    md.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (Map.Entry<Follower, List<Row>> e : by.entrySet()) {
      List<Row> list = e.getValue();
      double crossRms = 0;
      double crossMax = 0;
      double posRms = 0;
      double along = 0;
      double head = 0;
      double headMax = 0;
      double fin = 0;
      double finH = 0;
      double finT = 0;
      double total = 0;
      double acc = 0;
      double jerk = 0;
      int settled = 0;
      int viol = 0;
      for (Row r : list) {
        crossRms += r.crossRms;
        crossMax = Math.max(crossMax, r.crossMax);
        posRms += r.posRms;
        along += r.alongRms;
        head += r.headRmsDeg;
        headMax = Math.max(headMax, r.headMaxDeg);
        fin += r.finalPos;
        finH += r.finalHeadDeg;
        finT += r.finalTruth;
        total += r.totalS;
        acc = Math.max(acc, r.maxCmdAccel);
        jerk += r.rmsCmdJerk;
        viol += r.moduleViolations;
        if (!Double.isNaN(r.settleS)) {
          settled++;
        }
      }
      int k = list.size();
      md.append(
          String.format(
              Locale.ROOT,
              "| %s | %.2f | %.1f | %.2f | %.2f | %.2f | %.1f | %.2f | %.2f | %.2f | %d/%d | %.2f"
                  + " | %.1f | %.0f | %d |\n",
              e.getKey(),
              100 * crossRms / k,
              100 * crossMax,
              100 * posRms / k,
              100 * along / k,
              head / k,
              headMax,
              100 * fin / k,
              finH / k,
              100 * finT / k,
              settled,
              k,
              total,
              acc,
              jerk / k,
              viol));
    }
    Files.writeString(out.resolve(condition.name() + ".md"), md.toString());
    System.out.println("[followerbench]\n" + md);
  }
}
