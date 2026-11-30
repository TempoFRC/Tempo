// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.generated.TunerConstants;
import frc.robot.util.RobotBumpSim;
import java.util.List;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.Vector2;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.Arena2026Rebuilt;
import org.littletonrobotics.junction.Logger;

/**
 * Owns MapleSim drivetrain setup for SIMBOT. Phoenix 6 PID runs inside TalonFX sim state (same
 * gains as hardware); MapleSim provides sub-tick odometry via high-frequency cached positions. Call
 * updateSimulation() from Robot.simulationPeriodic() to advance physics and log ground truth.
 */
public class DriveSimulation {
  public final SwerveDriveSimulation simulation;
  private final SimPlantConfig plantConfig;
  private List<ModuleIOMapleSim> evaluationModuleIo = List.of();

  // Overlays realistic bump physics (Z/pitch/roll, climb-stall-slide) on maple-sim, which is 2D and
  // would otherwise let the robot "ghost" over the REBUILT bumps. Vendored, MIT (RobotBumpSim).
  private final RobotBumpSim bumpSim = new RobotBumpSim(Drive.getModuleTranslations());

  public DriveSimulation() {
    plantConfig = SimPlantConfig.current();
    // RobotBumpSim owns bump physics, so build the arena without bump obstacles.
    // must run before the first SimulatedArena.getInstance().
    SimulatedArena.overrideInstance(new Arena2026Rebuilt(false));
    var moduleSimConfig =
        new SwerveModuleSimulationConfig(
            // Non-FOC Kraken: maple-sim's FOC model produces NaN. Sim plant only.
            DCMotor.getKrakenX60(1),
            DCMotor.getKrakenX60(1),
            TunerConstants.FrontLeft.DriveMotorGearRatio,
            16.0,
            // stable sim friction-voltage values (drive 0.3 V, steer 0.5 V).
            Volts.of(0.3),
            Volts.of(0.5),
            Meters.of(TunerConstants.FrontLeft.WheelRadius),
            KilogramSquareMeters.of(0.05),
            // Approximate SDS wheel grip with maple-sim's measured VEX Grip V2 COF of 1.916.
            // the SLS-printed wheel preset has a COF of 2.106.
            COTS.WHEELS.VEX_GRIP_V2.cof);

    simulation =
        new SwerveDriveSimulation(
            DriveTrainSimulationConfig.Default()
                .withRobotMass(Kilograms.of(plantConfig.massKg()))
                .withBumperSize(
                    Meters.of(TunerConstants.robotWidthX), Meters.of(TunerConstants.robotWidthY))
                .withTrackLengthTrackWidth(
                    Meters.of(TunerConstants.trackWidthX), Meters.of(TunerConstants.trackWidthY))
                .withGyro(COTS.ofPigeon2())
                .withSwerveModule(moduleSimConfig),
            new Pose2d(2.0, 2.0, Rotation2d.kZero));

    // MapleSim derives rotational inertia from bumper density. The frozen evaluation descriptor
    // carries a real inertia independently, so replace the body mass immediately after construction
    // and before it enters the arena. Linear mass and rotational inertia now both match evidence.
    simulation.setMass(new Mass(new Vector2(), plantConfig.massKg(), plantConfig.inertiaKgM2()));

    SimulatedArena.getInstance().addDriveTrainSimulation(simulation);
  }

  public void updateSimulation() {
    SimulatedArena.getInstance().simulationPeriodic();
    // Overlay bump physics on maple-sim's truth: below ~1.8 m/s the ascending face
    // stalls the robot. The corrected 2D pose is pushed back while on the ramp.
    Pose2d simPose = simulation.getSimulatedDriveTrainPose();
    ChassisSpeeds fieldSpeeds = simulation.getDriveTrainSimulatedChassisSpeedsFieldRelative();
    Pose3d simPose3d = bumpSim.update(simPose, fieldSpeeds, 5);
    if (bumpSim.isOnRamp()) {
      simulation.setSimulationWorldPose(bumpSim.getSimWorldPose(simPose));
    }
    Logger.recordOutput("FieldSimulation/RobotPosition", simulation.getSimulatedDriveTrainPose());
    Logger.recordOutput("FieldSimulation/RobotPosition3d", simPose3d);
    // Bump-sim diagnostics: onRamp flips true the instant a module touches the ascending face;
    // poseX/fieldVx show where the robot stops and how fast it hit (need ~1.8 m/s to crest).
    Logger.recordOutput("BumpSim/onRamp", bumpSim.isOnRamp());
    Logger.recordOutput("BumpSim/poseX", simPose.getX());
    Logger.recordOutput("BumpSim/fieldVx", fieldSpeeds.vxMetersPerSecond);
    Logger.recordOutput("BumpSim/pose3dZ", simPose3d.getZ());
  }

  public Drive buildDrive() {
    var modules = simulation.getModules();
    // Robot-side sim loops (ModuleIOMapleSim), not the Phoenix-in-the-loop TalonFX sim: Phoenix 6
    // sim devices are wall-clock-paced, so any faster-than-realtime or overrunning loop starves
    // their sensor ingestion and the steer closed loop degrades to open loop (see
    // ModuleIOMapleSim's class doc + SteerStepResponseTest).
    evaluationModuleIo =
        List.of(
            new ModuleIOMapleSim(modules[0], plantConfig),
            new ModuleIOMapleSim(modules[1], plantConfig),
            new ModuleIOMapleSim(modules[2], plantConfig),
            new ModuleIOMapleSim(modules[3], plantConfig));
    var drive =
        new Drive(
            new GyroIOSim(simulation.getGyroSimulation()),
            TunerConstants.FrontLeft.WheelRadius,
            evaluationModuleIo.get(0),
            evaluationModuleIo.get(1),
            evaluationModuleIo.get(2),
            evaluationModuleIo.get(3));
    // keep the maple-sim physics body in sync whenever Drive.setPose is called
    // (e.g. from test fixtures that seed the robot at a known location). A pose
    // reset means "the robot is now exactly here, at rest", so the body must be
    // brought to a full stop too: maple-sim's setSimulationWorldPose() teleports
    // the body and zeroes its linear velocity but leaves angular
    // velocity untouched, so setRobotSpeeds(0) follows it to clear both.
    // without that, leftover spin from a previous run survives the teleport and
    // the freshly-seeded robot starts rotating instead of sitting still.
    drive.setSimPoseResetCallback(
        pose -> {
          simulation.setSimulationWorldPose(pose);
          simulation.setRobotSpeeds(new ChassisSpeeds());
          // the bump overlay must forget any in-progress ramp interaction too, or a
          // run that ended wedged on a ramp holds the body at the stale ramp X and
          // every later run in the JVM starts from that stale ramp state.
          bumpSim.reset();
        });
    // seed the pose estimator at MapleSim's spawn position so both views
    // of the robot start at the same place on the field.
    drive.setPose(simulation.getSimulatedDriveTrainPose());
    return drive;
  }

  public SimPlantConfig plantConfig() {
    return plantConfig;
  }

  /** one coherent post-periodic electrical snapshot for each simulated module. */
  public List<ModuleIOMapleSim.VoltageSnapshot> voltageSnapshots() {
    if (evaluationModuleIo.size() != 4) {
      throw new IllegalStateException("simulated drive modules have not been built");
    }
    return evaluationModuleIo.stream().map(ModuleIOMapleSim::voltageSnapshot).toList();
  }
}
