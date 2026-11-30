// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import com.tempo.PIDConstants;
import com.tempo.config.BumperConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.TempoConfig;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.RobotState;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.odometry.OdometryThreads;
import frc.robot.util.LoggedTracer;
import frc.robot.util.LoggedTunableNumber;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;
import lombok.Getter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {

  public enum Goal {
    TELEOP,
    AIM_AND_DRIVE,
    SHOOT_LOCKED,
    AUTO_PATH,
    CHARACTERIZE,
    X_LOCK
  }

  public enum State {
    DRIVING,
    DRIVING_REDUCED,
    AIMING,
    SHOOT_LOCKED,
    PATHING,
    PATHING_REDUCED,
    X_LOCKED,
    CHARACTERIZING,
    DISABLED
  }

  // Speed limit tunables
  private static final LoggedTunableNumber speedFull =
      new LoggedTunableNumber("Drive/SpeedLimit/Full", 1.0);
  private static final LoggedTunableNumber speedReduced =
      new LoggedTunableNumber("Drive/SpeedLimit/Reduced", 0.7);
  private static final LoggedTunableNumber speedAiming =
      new LoggedTunableNumber("Drive/SpeedLimit/Aiming", 0.4);
  private static final LoggedTunableNumber speedShootLocked =
      new LoggedTunableNumber("Drive/SpeedLimit/ShootLocked", 0.25);
  private static final LoggedTunableNumber speedPathReduced =
      new LoggedTunableNumber("Drive/SpeedLimit/PathReduced", 0.85);

  // constants
  static final double ODOMETRY_FREQUENCY = TunerConstants.kCANBus.isNetworkFD() ? 250.0 : 100.0;
  public static final double DRIVE_BASE_RADIUS =
      Math.max(
          Math.max(
              Math.hypot(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
              Math.hypot(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY)),
          Math.max(
              Math.hypot(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
              Math.hypot(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)));

  public static final double ROBOT_MASS_KG = 60.6226203;
  public static final double ROBOT_MOI = 6.883;
  public static final double WHEEL_COF = 2.0;

  // Path-following gains, live in tuning mode: Tempo samples them at 5 Hz and a running
  // path takes a new value at once. The defaults are Tempo's own, 8 and 6.
  private static final LoggedTunableNumber pathTranslationKp =
      new LoggedTunableNumber("Drive/Path/TranslationKp", 8.0);
  private static final LoggedTunableNumber pathTranslationKd =
      new LoggedTunableNumber("Drive/Path/TranslationKd", 0.0);
  private static final LoggedTunableNumber pathRotationKp =
      new LoggedTunableNumber("Drive/Path/RotationKp", 6.0);

  // Built straight from the CTRE TunerConstants file. Replanning and tolerances
  // default. The Drive constructor (and the sim fixture) apply it; a field pack goes
  // in with .withGamePack(...).
  public static TempoConfig tempoConfig() {
    return new TempoConfig()
        .withModule(
            new ModuleConfigs()
                .wheelRadius(TunerConstants.FrontLeft.WheelRadius)
                .topSpeed(TunerConstants.kSpeedAt12Volts)
                .cof(WHEEL_COF)
                .motor(DCMotor.getKrakenX60Foc(1))
                .ratio(TunerConstants.FrontLeft.DriveMotorGearRatio)
                .statorCurrentLimit(TunerConstants.FrontLeft.SlipCurrent))
        .withMass(Kilograms.of(ROBOT_MASS_KG))
        .withModuleOffsets(getModuleTranslations())
        // heading references slew-limit at the sim chassis's measured 2.5 rad/s maximum.
        .withLimits(new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(2.5)))
        // Feedforward lead: the time a commanded speed takes to reach the wheels. Tempo's
        // commands stay within each leg's acceleration limit, so feedback cannot make up a
        // lag this leaves out. The simulated chassis reaches a commanded speed about 100 ms
        // later (2026-10-16, S1 straight: measured speed 0.31 m/s behind a command ramping
        // at 3 m/s^2); the real chassis is set at one control loop.
        .withLag(Milliseconds.of(Constants.getMode() == Mode.SIM ? 100 : 20))
        // About 2 cm conservative vs the real chassis; measure before trusting tight corridors.
        .withFrame(0.7, 0.7)
        .withBumpers(new BumperConfigs().thickness(0.09))
        // a leg over 8 m plans its first 3 m first and drives while the rest is planned.
        .withReplanning(new ReplanningConfigs().openingFirst(true))
        .withTunablePID(
            () -> new PIDConstants(pathTranslationKp.get(), 0.0, pathTranslationKd.get()),
            () -> new PIDConstants(pathRotationKp.get()));
  }

  // Fields
  public static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4];
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());

  @Getter private Goal goal = Goal.TELEOP;
  @Getter private State state = State.DRIVING;

  private final SwerveModuleState[] cachedModuleStates = {
    new SwerveModuleState(), new SwerveModuleState(),
    new SwerveModuleState(), new SwerveModuleState()
  };
  private ChassisSpeeds cachedChassisSpeeds = new ChassisSpeeds();

  // Diagnostic snapshots (for TempoDiag): last commanded module setpoints and the raw
  // chassis-speeds command Tempo handed runVelocity, so a diagnostic can compare commanded vs
  // measured per module and at the chassis level.
  private SwerveModuleState[] lastCommandedModuleStates = {
    new SwerveModuleState(), new SwerveModuleState(),
    new SwerveModuleState(), new SwerveModuleState()
  };
  private ChassisSpeeds lastCommandedChassisSpeeds = new ChassisSpeeds();

  /**
   * optional callback invoked by {@link #setPose} to sync the maple-sim physics body when running
   * under DriveSimulation. Null on COMPBOT/PRACBOT where no physics sim exists. Volatile: set once
   * during container construction but read from the periodic thread.
   */
  private volatile Consumer<Pose2d> simPoseResetCallback = null;

  /** register a callback that keeps the maple-sim physics body in sync with pose resets. */
  public void setSimPoseResetCallback(Consumer<Pose2d> callback) {
    this.simPoseResetCallback = callback;
  }

  // Constructor

  /**
   * @param wheelRadiusMeters the wheel radius of the module IOs being passed in. It must come from
   *     the same stack as {@code flModuleIO} and friends; the CTRE-generated constants and the
   *     hand-configured {@code DriveConstants} do not agree on it, and this is the only place wheel
   *     rotations become meters.
   */
  public Drive(
      GyroIO gyroIO,
      double wheelRadiusMeters,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0, wheelRadiusMeters);
    modules[1] = new Module(frModuleIO, 1, wheelRadiusMeters);
    modules[2] = new Module(blModuleIO, 2, wheelRadiusMeters);
    modules[3] = new Module(brModuleIO, 3, wheelRadiusMeters);

    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);
    PhoenixOdometryThread.getInstance().start();
    // the composed stack's module IOs register their signals with a generic odometry thread as
    // they are constructed (which happens before this constructor body runs). Starting it here
    // is a no-op when nothing registered, i.e. when the CTRE stack is in use.
    OdometryThreads.startRegistered();
    RobotState.getInstance().initPoseEstimator(kinematics);

    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null, null, null, (s) -> Logger.recordOutput("Drive/SysIdState", s.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  // goal setter

  public void setGoal(Goal goal) {
    this.goal = goal;
  }

  // Periodic

  @Override
  public void periodic() {
    odometryLock.lock();
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // Odometry -> RobotState
    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    for (int i = 0; i < sampleTimestamps.length; i++) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      for (int m = 0; m < 4; m++) {
        modulePositions[m] = modules[m].getOdometryPositions()[i];
      }
      RobotState.getInstance()
          .addOdometryObservation(
              sampleTimestamps[i],
              gyroInputs.connected ? gyroInputs.odometryYawPositions[i] : Rotation2d.kZero,
              gyroInputs.connected,
              modulePositions,
              kinematics,
              gyroInputs.pitchPosition,
              gyroInputs.rollPosition);
    }

    for (int i = 0; i < 4; i++) {
      cachedModuleStates[i].speedMetersPerSecond = modules[i].getVelocityMetersPerSec();
      cachedModuleStates[i].angle = modules[i].getAngle();
    }
    cachedChassisSpeeds = kinematics.toChassisSpeeds(cachedModuleStates);
    RobotState.getInstance().setMeasuredSpeeds(cachedChassisSpeeds);

    double totalCurrent = 0.0;
    for (var module : modules) {
      totalCurrent += module.getDriveCurrentAmps() + module.getTurnCurrentAmps();
    }
    RobotState.getInstance().setDriveCurrentDraw(totalCurrent);

    // evaluate state
    state = evaluateState();

    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.getMode() != Mode.SIM);

    Logger.recordOutput("Drive/Goal", goal.toString());
    Logger.recordOutput("Drive/State", state.toString());
    Logger.recordOutput("Drive/SpeedMultiplier", getSpeedMultiplier());
    LoggedTracer.record("Drive");
  }

  // State machine

  private State evaluateState() {
    if (DriverStation.isDisabled()) return State.DISABLED;

    if (goal == Goal.X_LOCK) return State.X_LOCKED;
    if (goal == Goal.CHARACTERIZE) return State.CHARACTERIZING;

    boolean robotBusy = isRobotDrawingHeavyCurrent();

    return switch (goal) {
      case TELEOP -> robotBusy ? State.DRIVING_REDUCED : State.DRIVING;
      case AIM_AND_DRIVE -> State.AIMING;
      case SHOOT_LOCKED -> State.SHOOT_LOCKED;
      case AUTO_PATH -> robotBusy ? State.PATHING_REDUCED : State.PATHING;
      default -> State.DRIVING;
    };
  }

  private boolean isRobotDrawingHeavyCurrent() {
    var ssActivity = RobotState.getInstance().getSuperstructureActivity();
    var intakeActivity = RobotState.getInstance().getIntakeActivity();

    return ssActivity == RobotState.SuperstructureActivity.SHOOTING
        || ssActivity == RobotState.SuperstructureActivity.PREPARING
        || ssActivity == RobotState.SuperstructureActivity.INDEXING
        || intakeActivity == RobotState.IntakeActivity.INTAKING;
  }

  @AutoLogOutput(key = "Drive/SpeedMultiplier")
  public double getSpeedMultiplier() {
    return switch (state) {
      case DRIVING -> speedFull.get();
      case DRIVING_REDUCED -> speedReduced.get();
      case AIMING -> speedAiming.get();
      case SHOOT_LOCKED -> speedShootLocked.get();
      case PATHING -> speedFull.get();
      case PATHING_REDUCED -> speedPathReduced.get();
      case X_LOCKED, DISABLED, CHARACTERIZING -> speedFull.get();
    };
  }

  // velocity (applies the state-based speed multiplier; teleop/manual callers)

  public void runVelocity(ChassisSpeeds speeds) {
    double multiplier = getSpeedMultiplier();
    runVelocityRaw(
        new ChassisSpeeds(
            speeds.vxMetersPerSecond * multiplier,
            speeds.vyMetersPerSecond * multiplier,
            speeds.omegaRadiansPerSecond));
  }

  /**
   * execute a robot-relative velocity command exactly as given: no state-based speed multiplier.
   *
   * <p>this is the entry point for closed-loop path followers (Tempo, PathPlanner): their control
   * law already chose the velocity, and scaling it behind their back (e.g. 0.7x while the intake
   * runs) injects a persistent tracking error the follower then fights with feedback and replans.
   * Slowing an auto is done through trajectory constraints, not output scaling.
   */
  public void runVelocityRaw(ChassisSpeeds speeds) {
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, TunerConstants.kSpeedAt12Volts);
    lastCommandedChassisSpeeds = speeds; // robot-frame command (what the modules chase)
    lastCommandedModuleStates = setpointStates;

    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /**
   * applies exactly one Rust force result branch. This method never invokes the WPILib kinematics,
   * optimization, cosine scaling, or desaturation path when force data are selected.
   */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  // SysId

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  // Getters

  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    return cachedModuleStates;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return cachedChassisSpeeds;
  }

  // Diagnostic accessors (used by TempoDiag)
  /** measured module states (angle + speed) from the encoders this tick. */
  public SwerveModuleState[] getMeasuredModuleStates() {
    return cachedModuleStates.clone();
  }

  /** Last commanded (desaturated) module setpoints handed to the modules. */
  public SwerveModuleState[] getCommandedModuleStates() {
    return lastCommandedModuleStates.clone();
  }

  /** measured robot-frame chassis speeds (from module encoders) this tick. */
  public ChassisSpeeds getMeasuredChassisSpeeds() {
    return cachedChassisSpeeds;
  }

  /** Last commanded robot-frame chassis speeds (post speed-multiplier) Tempo asked for. */
  public ChassisSpeeds getCommandedChassisSpeeds() {
    return lastCommandedChassisSpeeds;
  }

  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return RobotState.getInstance().getEstimatedPose();
  }

  public Rotation2d getRotation() {
    return RobotState.getInstance().getRotation();
  }

  public ChassisSpeeds getFieldVelocity() {
    return RobotState.getInstance().getFieldVelocity();
  }

  public void setPose(Pose2d pose) {
    RobotState.getInstance().resetPose(pose);
    if (simPoseResetCallback != null) simPoseResetCallback.accept(pose);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    RobotState.getInstance()
        .addVisionMeasurement(visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  public double getYawVelocityRadPerSec() {
    return gyroInputs.yawVelocityRadPerSec;
  }

  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DRIVE_BASE_RADIUS;
  }

  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
      new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
      new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
      new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
