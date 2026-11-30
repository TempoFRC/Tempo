// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArraySubscriber;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.zonecontroller.RebuiltZones;
import frc.robot.zonecontroller.ZoneController;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class RobotState {

  private static RobotState instance;

  public static RobotState getInstance() {
    if (instance == null) instance = new RobotState();
    return instance;
  }

  // Pose Estimation
  private SwerveDrivePoseEstimator poseEstimator;
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };

  // Tilted wheels measure ramp-surface travel; only cos(tilt) is horizontal. Ramp is
  // about 8 degrees; threshold below that.
  private static final double BUMP_PITCH_THRESHOLD_RAD = Math.toRadians(5.0);
  private final SwerveModulePosition[] correctedModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private boolean wasOnBump = false;

  // Vision activity: updated by Vision subsystem each time a pose is accepted
  private double lastVisionTimestamp = Double.NEGATIVE_INFINITY;
  private static final double VISION_TIMEOUT_SEC = 0.5;

  // Velocities
  private final AtomicReference<ChassisSpeeds> measuredChassisSpeeds =
      new AtomicReference<>(new ChassisSpeeds());
  private final AtomicReference<ChassisSpeeds> desiredChassisSpeeds =
      new AtomicReference<>(new ChassisSpeeds());

  // Mechanism State
  private final AtomicReference<Double> shooterVelocityRPM = new AtomicReference<>(0.0);
  private final AtomicReference<Double> transferVelocityRPM = new AtomicReference<>(0.0);
  private final AtomicReference<Double> floorVelocityRPM = new AtomicReference<>(0.0);
  private final AtomicReference<Double> wallVelocityRPM = new AtomicReference<>(0.0);
  private final AtomicReference<Double> rollersVelocityRPM = new AtomicReference<>(0.0);
  private final AtomicReference<Double> hoodAngleDeg = new AtomicReference<>(0.0);
  private final AtomicReference<Double> pivotDeg = new AtomicReference<>(0.0);

  // current draw tracking
  private final AtomicReference<Double> driveCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> shooterCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> transferCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> floorCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> wallCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> hoodCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> pivotCurrentDraw = new AtomicReference<>(0.0);
  private final AtomicReference<Double> rollersCurrentDraw = new AtomicReference<>(0.0);

  // Activity state
  private final AtomicReference<SuperstructureActivity> superstructureActivity =
      new AtomicReference<>(SuperstructureActivity.IDLE);
  private final AtomicReference<IntakeActivity> intakeActivity =
      new AtomicReference<>(IntakeActivity.IDLE);

  public enum SuperstructureActivity {
    IDLE,
    PREPARING,
    SHOOTING,
    INDEXING,
    UNCLOGGING,
    UNDEXING,
    FERRYING,
    STOWING
  }

  public enum IntakeActivity {
    IDLE,
    DEPLOYING,
    INTAKING,
    STOWING,
    FEEDING
  }

  // shot parameters
  public enum ShotMode {
    AUTO,
    FORCE_HUB,
    FORCE_FERRY
  }

  private final AtomicReference<ShotMode> shotMode = new AtomicReference<>(ShotMode.AUTO);

  private RobotState() {
    SmartDashboard.putData("Field", field);
  }

  public void initPoseEstimator(SwerveDriveKinematics kinematics) {
    poseEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, rawGyroRotation, lastModulePositions, Pose2d.kZero);
  }

  public void addOdometryObservation(
      double timestamp,
      Rotation2d gyroAngle,
      boolean gyroConnected,
      SwerveModulePosition[] modulePositions,
      SwerveDriveKinematics kinematics,
      Rotation2d gyroPitch,
      Rotation2d gyroRoll) {
    if (gyroConnected) {
      rawGyroRotation = gyroAngle;
    } else {
      var twist = kinematics.toTwist2d(lastModulePositions, modulePositions);
      rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
    }

    double pitchRad = gyroPitch.getRadians();
    double rollRad = gyroRoll.getRadians();
    double tiltRad = Math.sqrt(pitchRad * pitchRad + rollRad * rollRad);
    boolean onBump = tiltRad > BUMP_PITCH_THRESHOLD_RAD;

    if (onBump) {
      // Scale each module's delta by cos(tilt): only the horizontal component of
      // ramp-surface travel counts toward 2D position.
      double scale = Math.cos(tiltRad);
      for (int i = 0; i < modulePositions.length; i++) {
        double delta = modulePositions[i].distanceMeters - lastModulePositions[i].distanceMeters;
        correctedModulePositions[i] =
            new SwerveModulePosition(
                correctedModulePositions[i].distanceMeters + delta * scale,
                modulePositions[i].angle);
      }
    } else {
      // Mirror real positions into corrected.
      for (int i = 0; i < modulePositions.length; i++) {
        correctedModulePositions[i] =
            new SwerveModulePosition(modulePositions[i].distanceMeters, modulePositions[i].angle);
      }
      if (wasOnBump) {
        // Resync the estimator's module-position baseline so it treats the corrected
        // positions (not the raw encoder values) as the new reference point.
        poseEstimator.resetPosition(
            rawGyroRotation, correctedModulePositions, poseEstimator.getEstimatedPosition());
      }
    }

    lastModulePositions = modulePositions;
    poseEstimator.updateWithTime(timestamp, rawGyroRotation, correctedModulePositions);
    wasOnBump = onBump;
  }

  public boolean isOnBump() {
    return wasOnBump;
  }

  public void addVisionMeasurement(Pose2d visionPose, double timestamp, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(visionPose, timestamp, stdDevs);
  }

  public void markVisionActive() {
    lastVisionTimestamp = Timer.getFPGATimestamp();
  }

  public boolean hasVision() {
    return Timer.getFPGATimestamp() - lastVisionTimestamp < VISION_TIMEOUT_SEC;
  }

  public void resetPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, lastModulePositions, pose);
  }

  // Sim-only: pins getEstimatedPose() to maple-sim truth (SIMBOT has no vision to bound
  // drift). The headless tests clear it.
  private java.util.function.Supplier<Pose2d> simTruePoseSupplier = null;

  /** Route {@link #getEstimatedPose()} to a ground-truth source (sim only). Null to clear. */
  public void setSimTruePoseSupplier(java.util.function.Supplier<Pose2d> supplier) {
    this.simTruePoseSupplier = supplier;
  }

  @AutoLogOutput(key = "RobotState/EstimatedPose")
  public Pose2d getEstimatedPose() {
    if (simTruePoseSupplier != null) {
      return simTruePoseSupplier.get();
    }
    return poseEstimator != null ? poseEstimator.getEstimatedPosition() : Pose2d.kZero;
  }

  public Rotation2d getRotation() {
    return getEstimatedPose().getRotation();
  }

  // velocity methods

  public void setMeasuredSpeeds(ChassisSpeeds speeds) {
    measuredChassisSpeeds.set(speeds);
  }

  public void setDesiredSpeeds(ChassisSpeeds speeds) {
    desiredChassisSpeeds.set(speeds);
  }

  public ChassisSpeeds getMeasuredSpeeds() {
    return measuredChassisSpeeds.get();
  }

  public ChassisSpeeds getFieldVelocity() {
    ChassisSpeeds robot = measuredChassisSpeeds.get();
    Rotation2d heading = getRotation();
    double cos = heading.getCos();
    double sin = heading.getSin();
    return new ChassisSpeeds(
        robot.vxMetersPerSecond * cos - robot.vyMetersPerSecond * sin,
        robot.vxMetersPerSecond * sin + robot.vyMetersPerSecond * cos,
        robot.omegaRadiansPerSecond);
  }

  // Mechanism state setters

  public void setShooterVelocityRPM(double rpm) {
    shooterVelocityRPM.set(rpm);
  }

  public void setTransferVelocityRPM(double rpm) {
    transferVelocityRPM.set(rpm);
  }

  public void setFloorVelocityRPM(double rpm) {
    floorVelocityRPM.set(rpm);
  }

  public void setWallVelocityRPM(double rpm) {
    wallVelocityRPM.set(rpm);
  }

  public void setRollersVelocityRPM(double rpm) {
    rollersVelocityRPM.set(rpm);
  }

  public void setHoodAngleDeg(double deg) {
    hoodAngleDeg.set(deg);
  }

  public void setPivotDeg(double deg) {
    pivotDeg.set(deg);
  }

  public double getShooterVelocityRPM() {
    return shooterVelocityRPM.get();
  }

  public double getTransferVelocityRPM() {
    return transferVelocityRPM.get();
  }

  public double getFloorVelocityRPM() {
    return floorVelocityRPM.get();
  }

  public double getWallVelocityRPM() {
    return wallVelocityRPM.get();
  }

  public double getRollersVelocityRPM() {
    return rollersVelocityRPM.get();
  }

  public double getHoodAngleDeg() {
    return hoodAngleDeg.get();
  }

  public double getPivotDeg() {
    return pivotDeg.get();
  }

  // current draw setters

  public void setDriveCurrentDraw(double amps) {
    driveCurrentDraw.set(amps);
  }

  public void setShooterCurrentDraw(double amps) {
    shooterCurrentDraw.set(amps);
  }

  public void setHoodCurrentDraw(double amps) {
    hoodCurrentDraw.set(amps);
  }

  public void setTransferCurrentDraw(double amps) {
    transferCurrentDraw.set(amps);
  }

  public void setWallCurrentDraw(double amps) {
    wallCurrentDraw.set(amps);
  }

  public void setFloorCurrentDraw(double amps) {
    floorCurrentDraw.set(amps);
  }

  public void setRollersCurrentDraw(double amps) {
    rollersCurrentDraw.set(amps);
  }

  public void setPivotCurrentDraw(double amps) {
    pivotCurrentDraw.set(amps);
  }

  public double getTotalCurrentDraw() {
    return driveCurrentDraw.get()
        + shooterCurrentDraw.get()
        + hoodCurrentDraw.get()
        + transferCurrentDraw.get()
        + wallCurrentDraw.get()
        + floorCurrentDraw.get()
        + rollersCurrentDraw.get()
        + pivotCurrentDraw.get();
  }

  // Activity State

  public void setSuperstructureActivity(SuperstructureActivity activity) {
    superstructureActivity.set(activity);
  }

  public SuperstructureActivity getSuperstructureActivity() {
    return superstructureActivity.get();
  }

  public void setIntakeActivity(IntakeActivity activity) {
    intakeActivity.set(activity);
  }

  public IntakeActivity getIntakeActivity() {
    return intakeActivity.get();
  }

  // shot mode

  public void setShotMode(ShotMode mode) {
    shotMode.set(mode);
  }

  public ShotMode getShotMode() {
    return shotMode.get();
  }

  public Translation2d getAimTarget() {
    return ZoneController.getInstance().getAimTarget();
  }

  public boolean shouldFerry() {
    return ZoneController.getInstance().shouldFerry();
  }

  public boolean shouldStowHood() {
    return ZoneController.getInstance().shouldStowHood();
  }

  public boolean canScoreFromHere() {
    Translation2d pos = getEstimatedPose().getTranslation();
    boolean inAllianceZone =
        frc.robot.zonecontroller.RebuiltZones.allianceZone().containsPoint(pos);
    SuperstructureActivity activity = getSuperstructureActivity();
    boolean mechanismReady =
        activity == SuperstructureActivity.PREPARING || activity == SuperstructureActivity.SHOOTING;
    return inAllianceZone && mechanismReady;
  }

  /** returns true if the robot is in the alliance zone (valid scoring area). */
  public boolean isInAllianceZone() {
    Translation2d pos = getEstimatedPose().getTranslation();
    return RebuiltZones.allianceZone().containsPoint(pos);
  }

  /** returns true if the robot is in the neutral zone. */
  public boolean isInNeutralZone() {
    Translation2d pos = getEstimatedPose().getTranslation();
    return RebuiltZones.neutralZone().containsPoint(pos);
  }

  // Monotonic path length of the estimated pose, meters. Field-day odometry scale check: note
  // the value, push the robot a tape-measured distance (works while disabled), read the delta.
  // a delta that disagrees with the tape means wheel radius or gear ratio is wrong.
  private double odometryTravelM = 0.0;
  private Pose2d lastTravelPose = null;

  private final Field2d field = new Field2d();

  // Mirror the library's Tempo/PlannedPath topic onto the Field2d.
  private final StructArraySubscriber<Pose2d> plannedPathSub =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Tempo/PlannedPath", Pose2d.struct)
          .subscribe(new Pose2d[0]);

  public void updateLogger() {
    Logger.recordOutput("RobotState/OnBump", wasOnBump);
    Logger.recordOutput("RobotState/ShotMode", shotMode.get().toString());
    Logger.recordOutput("RobotState/ShooterVelocityRPM", getShooterVelocityRPM());
    Logger.recordOutput("RobotState/TransferVelocityRPM", getTransferVelocityRPM());
    Logger.recordOutput("RobotState/FloorVelocityRPM", getFloorVelocityRPM());
    Logger.recordOutput("RobotState/WallVelocityRPM", getWallVelocityRPM());
    Logger.recordOutput("RobotState/HoodAngleDeg", getHoodAngleDeg());
    Logger.recordOutput("RobotState/PivotDeg", getPivotDeg());

    double cDrive = driveCurrentDraw.get();
    double cShooter = shooterCurrentDraw.get();
    double cHood = hoodCurrentDraw.get();
    double cWall = wallCurrentDraw.get();
    double cTransfer = transferCurrentDraw.get();
    double cFloor = floorCurrentDraw.get();
    double cPivot = pivotCurrentDraw.get();
    double cRollers = rollersCurrentDraw.get();
    Logger.recordOutput("RobotState/Current/Drive", cDrive);
    Logger.recordOutput("RobotState/Current/Shooter", cShooter);
    Logger.recordOutput("RobotState/Current/Hood", cHood);
    Logger.recordOutput("RobotState/Current/Wall", cWall);
    Logger.recordOutput("RobotState/Current/Transfer", cTransfer);
    Logger.recordOutput("RobotState/Current/Floor", cFloor);
    Logger.recordOutput("RobotState/Current/Pivot", cPivot);
    Logger.recordOutput("RobotState/Current/Rollers", cRollers);
    Logger.recordOutput(
        "RobotState/Current/Total",
        cDrive + cShooter + cHood + cTransfer + cWall + cFloor + cRollers + cPivot);

    Logger.recordOutput(
        "RobotState/Activity/Superstructure", superstructureActivity.get().toString());
    Logger.recordOutput("RobotState/Activity/Intake", intakeActivity.get().toString());

    Logger.recordOutput("RobotState/pos", getEstimatedPose());

    // Odometry travel accumulator (push-test tool). Ignore teleport-sized jumps (pose reset,
    // vision yank) so the accumulator reflects rolled distance, not localization corrections.
    Pose2d travelPose = getEstimatedPose();
    if (lastTravelPose != null) {
      double step = travelPose.getTranslation().getDistance(lastTravelPose.getTranslation());
      if (step < 0.5) {
        odometryTravelM += step;
      }
    }
    lastTravelPose = travelPose;
    Logger.recordOutput("RobotState/OdometryTravelM", odometryTravelM);

    // Sim only: a real robot must not instantiate a maple-sim arena just to publish poses.
    if (Constants.getMode() == Constants.Mode.SIM) {
      edu.wpi.first.math.geometry.Pose3d[] fuelPoses =
          org.ironmaple.simulation.SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
      // Publish to telemetry using AdvantageKit
      Logger.recordOutput("FieldSimulation/FuelPositions", fuelPoses);
    }

    field.setRobotPose(RobotState.getInstance().getEstimatedPose());
    // Overlay the Tempo trajectory the robot is currently following, so the Field
    // widget shows the robot driving along its planned path. Empty when no auto runs.
    Pose2d[] plannedPath = plannedPathSub.get();
    field.getObject("Tempo Path").setPoses(plannedPath);
    // Re-log through AdvantageKit so both land in RealOutputs and the .wpilog.
    Logger.recordOutput("Odometry/Robot", getEstimatedPose());
    Logger.recordOutput("Odometry/TempoPath", plannedPath);
  }

  public record ShotParameters(double rpm, double hoodDeg, boolean isFerry) {}
}
