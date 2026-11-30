// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static frc.robot.subsystems.vision.VisionConstants.*;

import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.Mode;
import frc.robot.RobotState.ShotMode;
import frc.robot.auto.AutoSelector;
import frc.robot.auto.pathplanner.PathPlannerRoutines;
import frc.robot.auto.pathplanner.PathPlannerSetup;
import frc.robot.auto.tempo.TempoRoutines;
import frc.robot.auto.tempo.TempoSetup;
import frc.robot.commands.AimUtil;
import frc.robot.commands.DriveCommands;
import frc.robot.controls.Controls;
import frc.robot.controls.xbox.ControlsXbox;
import frc.robot.controls.xbox.ControlsXboxSim;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveSimulation;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOReal;
import frc.robot.subsystems.drive.ModuleIOTalonFXReal;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;
import frc.robot.subsystems.drive.module.drive.DriveIOTalonFX;
import frc.robot.subsystems.drive.module.encoder.EncoderIOCANcoder;
import frc.robot.subsystems.drive.module.turn.TurnIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.pivot.PivotIO;
import frc.robot.subsystems.intake.pivot.PivotIOSim;
import frc.robot.subsystems.intake.pivot.PivotIOTalonFX;
import frc.robot.subsystems.intake.rollers.RollersIO;
import frc.robot.subsystems.intake.rollers.RollersIOSim;
import frc.robot.subsystems.intake.rollers.RollersIOTalonFX;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.floor.FloorIO;
import frc.robot.subsystems.superstructure.floor.FloorIOSim;
import frc.robot.subsystems.superstructure.floor.FloorIOTalonFX;
import frc.robot.subsystems.superstructure.hood.HoodIO;
import frc.robot.subsystems.superstructure.hood.HoodIOSim;
import frc.robot.subsystems.superstructure.hood.HoodIOTalonFX;
import frc.robot.subsystems.superstructure.shooter.ShooterIO;
import frc.robot.subsystems.superstructure.shooter.ShooterIOSim;
import frc.robot.subsystems.superstructure.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.superstructure.transfer.TransferIO;
import frc.robot.subsystems.superstructure.transfer.TransferIOSim;
import frc.robot.subsystems.superstructure.transfer.TransferIOTalonFX;
import frc.robot.subsystems.superstructure.wall.WallIO;
import frc.robot.subsystems.superstructure.wall.WallIOSim;
import frc.robot.subsystems.superstructure.wall.WallIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.TempoTrackingMonitor;
import frc.robot.util.WaypointRecorder;
import frc.robot.util.geometry.AllianceFlipUtil;
import frc.robot.zonecontroller.AvoidZone;
import frc.robot.zonecontroller.RebuiltZones;
import frc.robot.zonecontroller.ZoneController;
import frc.robot.zonecontroller.ZoneVisualizer;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {
  private Drive drive;
  private Vision vision;
  private Superstructure superstructure;
  private Intake intake;
  private DriveSimulation driveSimulation = null;
  private TempoTrackingMonitor trackingMonitor;

  private final ZoneVisualizer zoneVisualizer = new ZoneVisualizer();

  // Records the same pose the autos are followed against.
  private final WaypointRecorder waypoints =
      new WaypointRecorder(() -> RobotState.getInstance().getEstimatedPose());

  private final Controls controls;
  private final AutoSelector autos;
  private final Command goToPoseCommand;

  private Optional<Rotation2d> headingOverride = Optional.empty();

  private final LoggedDashboardChooser<ShotMode> shotModeChooser;

  public RobotContainer() {
    if (Constants.getMode() != Mode.REPLAY) {
      switch (Constants.getRobot()) {
        case COMPBOT -> {
          drive = buildDrive();
          superstructure =
              new Superstructure(
                  new ShooterIOTalonFX(),
                  new HoodIOTalonFX(),
                  new WallIOTalonFX(),
                  new TransferIOTalonFX(),
                  new FloorIOTalonFX());
          intake = new Intake(new PivotIOTalonFX(), new RollersIOTalonFX());
          vision = buildVision();
        }
        case PRACBOT -> {
          drive = buildDrive();
          vision = buildVision();
        }
        case SIMBOT -> {
          driveSimulation = new DriveSimulation();
          drive = driveSimulation.buildDrive();
          // SIMBOT has no vision IO, so pure odometry drifts; pin the pose to maple-sim
          // ground truth. The headless tests clear this to measure the real estimator.
          final DriveSimulation simForPose = driveSimulation;
          RobotState.getInstance()
              .setSimTruePoseSupplier(simForPose.simulation::getSimulatedDriveTrainPose);
          superstructure =
              new Superstructure(
                  new ShooterIOSim(),
                  new HoodIOSim(),
                  new WallIOSim(),
                  new TransferIOSim(),
                  new FloorIOSim());
          intake = new Intake(new PivotIOSim(), new RollersIOSim());

          // PhotonVision has a sim camera; Limelight does not, so TESTED keeps ground truth.
          if (Constants.visionStack == Constants.Stack.UNTESTED) {
            vision =
                new Vision(
                    drive::addVisionMeasurement,
                    new VisionIOPhotonVisionSim(
                        VisionConstants.leftCamName,
                        VisionConstants.leftCamTransform,
                        drive::getPose),
                    new VisionIOPhotonVisionSim(
                        VisionConstants.rightCamName,
                        VisionConstants.rightCamTransform,
                        drive::getPose));
          }
        }
      }
    }

    // No-op fallbacks
    if (drive == null) {
      drive =
          new Drive(
              new GyroIO() {},
              TunerConstants.FrontLeft.WheelRadius,
              new ModuleIO() {},
              new ModuleIO() {},
              new ModuleIO() {},
              new ModuleIO() {});
    }
    if (vision == null) {
      vision = new Vision(drive::addVisionMeasurement, new VisionIO[] {});
    }
    if (intake == null) {
      intake = new Intake(new PivotIO() {}, new RollersIO() {});
    }
    if (superstructure == null) {
      superstructure =
          new Superstructure(
              new ShooterIO() {},
              new HoodIO() {},
              new WallIO() {},
              new TransferIO() {},
              new FloorIO() {});
    }

    shotModeChooser = new LoggedDashboardChooser<>("Shot Mode");
    shotModeChooser.addDefaultOption("Auto", ShotMode.AUTO);
    shotModeChooser.addOption("Force Hub", ShotMode.FORCE_HUB);
    shotModeChooser.addOption("Force Ferry", ShotMode.FORCE_FERRY);

    if (Constants.tuningMode) {
      zoneVisualizer.addAllZones(RebuiltZones.allZones(), AvoidZone.allStructures());
    }

    // live Tempo tracking + collision diagnostic (logs TempoDiag/* every tick; watch in
    // AdvantageScope). Uses MapleSim's true pose in sim, the estimated pose on the real robot.
    final DriveSimulation simForDiag = driveSimulation;
    trackingMonitor =
        new TempoTrackingMonitor(
            () ->
                simForDiag != null
                    ? simForDiag.simulation.getSimulatedDriveTrainPose()
                    : RobotState.getInstance().getEstimatedPose(),
            drive);

    controls = createControls();

    // Auto providers are wired here, not inside Drive; that is what keeps them swappable.
    TempoSetup.configureDrive(drive);
    PathPlannerSetup.configureDrive(drive);
    autos =
        new AutoSelector(
            new TempoRoutines(drive, intake, superstructure), new PathPlannerRoutines());
    goToPoseCommand =
        Commands.defer(this::buildGoToPoseRoute, Set.of(drive))
            // a completed/stalled attempt samples the current live pose and lowers a fresh
            // Composer/TempoCommand root immediately while the control remains held.
            .repeatedly();
    configureBindings();
  }

  /**
   * the go-to-pose route, built fresh from the live pose on every press. No warmup wiring needed:
   * the boot field prebake bakes every terrain-crossing variant for both alliances, so even the
   * first press plans in one loop cycle.
   */
  Command buildGoToPoseRoute() {
    return Setlist.named("Teleop/goToPose attempt")
        .drive(
            Composer.startAt(RobotState.getInstance().getEstimatedPose())
                .resetOdometry(false)
                // conservative limits favor arriving through tight corridors.
                .limits(3.0, 3.0, 4.5)
                .to(new Pose2d(3.0, 3.0, Rotation2d.kZero))
                // the reference waits for a robot that falls behind, so friction
                // or defense cannot strand the reactive move mid-route.
                .control(com.tempo.Control.standard())
                // A leg over 8 m plans its first 3 m first and drives while the
                // rest is planned.
                .replanning(new com.tempo.config.ReplanningConfigs().openingFirst(true))
                // "bumpLeft" must match the deployed pack's id; the crossing point
                // moves up to 1 m inward toward its center when the direct leg misses it.
                .cross(
                    com.tempo.Terrain.named("bumpLeft")
                        .crossingDepth(edu.wpi.first.units.Units.Meters.of(1))))
        .command();
  }

  private void configureBindings() {
    // Drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            controls::getForward,
            controls::getStrafe,
            controls::getTurn,
            () -> headingOverride));

    controls
        .lockWheels()
        .whileTrue(
            Commands.run(() -> drive.setGoal(Drive.Goal.X_LOCK), drive)
                .finallyDo(() -> drive.setGoal(Drive.Goal.TELEOP)));

    controls
        .resetGyro()
        .onTrue(
            Commands.runOnce(
                    () ->
                        // Away from the driver station: heading 0 on blue, PI on red.
                        RobotState.getInstance()
                            .resetPose(
                                new Pose2d(
                                    RobotState.getInstance().getEstimatedPose().getTranslation(),
                                    AllianceFlipUtil.apply(Rotation2d.kZero))),
                    drive)
                .ignoringDisable(true));

    // Superstructure

    controls
        .shoot()
        .whileTrue(
            Commands.parallel(
                Commands.run(
                    () -> {
                      if (ZoneController.getInstance().shouldFerry()) {
                        superstructure.setGoal(Superstructure.Goal.FERRY);
                      } else {
                        superstructure.setGoal(Superstructure.Goal.SHOOT);
                      }
                      headingOverride = Optional.of(AimUtil.calculateHeading());
                      if (superstructure.getState() == Superstructure.SystemState.SHOOTING) {
                        drive.setGoal(Drive.Goal.SHOOT_LOCKED);
                      }
                    })))
        .onFalse(
            Commands.runOnce(
                () -> {
                  headingOverride = Optional.empty();
                  drive.setGoal(Drive.Goal.TELEOP);
                  superstructure.setGoal(Superstructure.Goal.IDLE);
                }));

    controls
        .forceFerryLeft()
        .whileTrue(
            Commands.parallel(
                Commands.run(
                    () -> {
                      superstructure.setGoal(Superstructure.Goal.FERRY);
                      Translation2d robot =
                          RobotState.getInstance().getEstimatedPose().getTranslation();
                      Translation2d target =
                          AllianceFlipUtil.apply(ZoneController.FERRY_LEFT_TARGET);
                      headingOverride = Optional.of(target.minus(robot).getAngle());
                    })))
        .onFalse(
            Commands.runOnce(
                () -> {
                  headingOverride = Optional.empty();
                  superstructure.setGoal(Superstructure.Goal.IDLE);
                }));

    controls
        .forceFerryRight()
        .whileTrue(
            Commands.parallel(
                Commands.run(
                    () -> {
                      superstructure.setGoal(Superstructure.Goal.FERRY);
                      Translation2d robot =
                          RobotState.getInstance().getEstimatedPose().getTranslation();
                      Translation2d target =
                          AllianceFlipUtil.apply(ZoneController.FERRY_RIGHT_TARGET);
                      headingOverride = Optional.of(target.minus(robot).getAngle());
                    })))
        .onFalse(
            Commands.runOnce(
                () -> {
                  headingOverride = Optional.empty();
                  superstructure.setGoal(Superstructure.Goal.IDLE);
                }));

    controls.stowHood().toggleOnTrue(superstructure.stowCommand());

    controls.shootBackup().whileTrue((superstructure.shootCommand()));

    controls.unclog().whileTrue(superstructure.unclogCommand());

    // Intake
    controls.intake().whileTrue(intake.intakeCommand());
    controls.stowIntake().onTrue(intake.stowCommand());

    controls.spit().whileTrue(intake.ejectCommand().alongWith(superstructure.undexCommand()));

    controls.goToPose().whileTrue(goToPoseCommand);

    // recording and dumping work while disabled so the robot can be positioned by hand.
    controls.recordWaypoint().onTrue(waypoints.recordCommand());
    controls.dumpWaypoints().onTrue(waypoints.dumpCommand());
  }

  public void periodic() {
    // Sync dashboard shot mode
    ShotMode dashMode = shotModeChooser.get();
    if (dashMode != null) {
      RobotState.getInstance().setShotMode(dashMode);
    }

    zoneVisualizer.periodic();
    RobotState.getInstance().updateLogger();
  }

  public void updateSimulation() {
    if (driveSimulation != null) driveSimulation.updateSimulation();
  }

  /** the maple-sim drivetrain (SIMBOT only; null on other robot types). */
  public DriveSimulation driveSimulation() {
    return driveSimulation;
  }

  /** the auto selected on the dashboard, or null when none is. */
  public Auto getAutonomousAuto() {
    return autos.get();
  }

  /**
   * the real drivetrain, in whichever hardware flavour {@link Constants#driveStack} selects.
   *
   * <p>both stacks implement the same {@code ModuleIO}/{@code GyroIO} interfaces, so this method is
   * the only place in the robot that knows which one is in use, which is what lets the
   * per-configuration branches differ by one constant instead of by a diff through Drive.
   */
  private static Drive buildDrive() {
    return switch (Constants.driveStack) {
      case TESTED ->
          new Drive(
              new GyroIOPigeon2(),
              TunerConstants.FrontLeft.WheelRadius,
              new ModuleIOTalonFXReal(TunerConstants.FrontLeft),
              new ModuleIOTalonFXReal(TunerConstants.FrontRight),
              new ModuleIOTalonFXReal(TunerConstants.BackLeft),
              new ModuleIOTalonFXReal(TunerConstants.BackRight));
      case UNTESTED ->
          new Drive(
              new GyroIOPigeon2(),
              DriveConstants.frontLeft.wheelRadiusMeters(),
              composedModule(DriveConstants.frontLeft),
              composedModule(DriveConstants.frontRight),
              composedModule(DriveConstants.backLeft),
              composedModule(DriveConstants.backRight));
    };
  }

  /**
   * the real vision layer, in whichever flavour {@link Constants#visionStack} selects.
   *
   * <p>Limelight is what this robot has scored with; the PhotonVision pair is wired but has not
   * been run on hardware. Both produce the same {@code VisionIO} inputs.
   */
  private Vision buildVision() {
    return switch (Constants.visionStack) {
      case TESTED ->
          new Vision(
              drive::addVisionMeasurement,
              new VisionIOLimelight(
                  VisionConstants.limelightName,
                  drive::getRotation,
                  () -> Math.toDegrees(drive.getYawVelocityRadPerSec())));
      case UNTESTED ->
          new Vision(
              drive::addVisionMeasurement,
              new VisionIOPhotonVision(
                  VisionConstants.leftCamName, VisionConstants.leftCamTransform),
              new VisionIOPhotonVision(
                  VisionConstants.rightCamName, VisionConstants.rightCamTransform));
    };
  }

  /**
   * one module built from the separate drive / turn / encoder IO layers.
   *
   * <p>the independent IO layers support these hardware choices: {@code DriveIOSpark} or {@code
   * DriveIOTalonFX}, {@code TurnIOSpark} or {@code TurnIOTalonFX}, {@code EncoderIOCANcoder},
   * {@code EncoderIORedux} or {@code EncoderIOSpark}. Sparks also need {@code SparkOdometryThread};
   * the gyro choices ({@code GyroIOPigeon2}, {@code GyroIONavX2}, {@code GyroIONavX3}, {@code
   * GyroIORedux}) are passed separately in {@link #buildDrive()}.
   */
  private static ModuleIOReal composedModule(DriveModuleConfig config) {
    return new ModuleIOReal(
        new DriveIOTalonFX(config), new TurnIOTalonFX(config), new EncoderIOCANcoder(config));
  }

  /** Sim reports controller axes differently than real hardware; see ControlsXboxSim. */
  private static Controls createControls() {
    return Constants.getMode() == Mode.SIM ? new ControlsXboxSim(0) : new ControlsXbox(0);
  }

  // Accessors (used by the simulation tests to build and drive the Tempo autos).
  public Drive drive() {
    return drive;
  }

  public Intake intake() {
    return intake;
  }

  public Superstructure superstructure() {
    return superstructure;
  }

  /** the live Tempo tracking/collision diagnostic (self-registers as a VirtualSubsystem). */
  public TempoTrackingMonitor trackingMonitor() {
    return trackingMonitor;
  }
}
