// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.constants;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.Constants;
import frc.robot.util.LoggedTunableNumber;

public class DriveConstants {
  public static final DriveConfig activeConfig =
      switch (Constants.getRobot()) {
        case COMPBOT, SIMBOT -> CompDriveConstants.config;
        case PRACBOT -> PracDriveConstants.config;
      };

  public static final CANBus canBus = activeConfig.canBus();
  public static final int pigeonId = activeConfig.pigeonId();
  public static final Pigeon2Configuration pigeonConfig = activeConfig.pigeonConfig();
  public static final double odometryFrequency = activeConfig.odometryFrequency();

  public static final double trackWidthX = activeConfig.trackWidthX();
  public static final double trackWidthY = activeConfig.trackWidthY();
  public static final double bumperLengthX = activeConfig.bumperLengthX();
  public static final double bumperWidthY = activeConfig.bumperWidthY();
  public static final double driveBaseRadius = activeConfig.driveBaseRadius();
  public static final LinearVelocity maxLinearSpeed = activeConfig.maxLinearSpeed();
  public static final double maxAngularSpeed = activeConfig.maxAngularSpeed();

  public static final double robotMassKg = activeConfig.robotMassKg();
  public static final double robotMoi = activeConfig.robotMoi();
  public static final double wheelCOF = activeConfig.wheelCOF();

  public static final DriveModuleConfig frontLeft = activeConfig.frontLeft();
  public static final DriveModuleConfig frontRight = activeConfig.frontRight();
  public static final DriveModuleConfig backLeft = activeConfig.backLeft();
  public static final DriveModuleConfig backRight = activeConfig.backRight();
  public static final DriveModuleConfig[] moduleConfigs = activeConfig.moduleConfigs();
  public static final Translation2d[] moduleTranslations = activeConfig.moduleTranslations();
  public static final double wheelRadiusMeters = frontLeft.wheelRadiusMeters();

  public static class PigeonConstants {
    public static final int id = pigeonId;
    public static final Pigeon2Configuration config = pigeonConfig;
  }

  public static class JoystickDrive {
    public static final double deadband = 0.1;
  }

  public static class SpeedLimits {
    public static final LoggedTunableNumber full =
        new LoggedTunableNumber("Drive/SpeedLimit/Full", 1.0);
    public static final LoggedTunableNumber orienting =
        new LoggedTunableNumber("Drive/SpeedLimit/Orienting", 0.4);
    public static final LoggedTunableNumber precision =
        new LoggedTunableNumber("Drive/SpeedLimit/Precision", 0.4);
    public static final LoggedTunableNumber chaseGamePiece =
        new LoggedTunableNumber("Drive/SpeedLimit/ChaseGamePiece", 1.0);
  }

  public static class HeadingControl {
    public static final LoggedTunableNumber orientKP =
        new LoggedTunableNumber("Drive/OrientKP", 12.0);
    public static final LoggedTunableNumber orientKD =
        new LoggedTunableNumber("Drive/OrientKD", 0.15);
    public static final LoggedTunableNumber orientOmegaCap =
        new LoggedTunableNumber("Drive/OrientOmegaCap", 8.0);
    public static final LoggedTunableNumber manualKP =
        new LoggedTunableNumber("Drive/ManualKP", 5.0);
    public static final LoggedTunableNumber manualKD =
        new LoggedTunableNumber("Drive/ManualKD", 0.4);
  }

  public static class GamePieceChase {
    public static final LoggedTunableNumber minSpeedMetersPerSec =
        new LoggedTunableNumber("Drive/GamePieceChase/MinSpeedMetersPerSec", 0.45);
    public static final LoggedTunableNumber maxSpeedMetersPerSec =
        new LoggedTunableNumber("Drive/GamePieceChase/MaxSpeedMetersPerSec", 3.4);
    public static final LoggedTunableNumber driveKP =
        new LoggedTunableNumber("Drive/GamePieceChase/DriveKP", 1.6);
    public static final LoggedTunableNumber turnKP =
        new LoggedTunableNumber("Drive/GamePieceChase/TurnKP", 4.5);
    public static final LoggedTunableNumber omegaCapRadPerSec =
        new LoggedTunableNumber("Drive/GamePieceChase/OmegaCapRadPerSec", 7.0);
    public static final LoggedTunableNumber stopDistanceMeters =
        new LoggedTunableNumber("Drive/GamePieceChase/StopDistanceMeters", 0.45);
    public static final LoggedTunableNumber fallbackSpeedMetersPerSec =
        new LoggedTunableNumber("Drive/GamePieceChase/FallbackSpeedMetersPerSec", 0.8);
  }

  public static class Characterization {
    public static final double sysIdPrepTime = 1.0;
    public static final double feedforwardStartDelay = 2.0;
    public static final double feedforwardRampRate = 0.1;
    public static final double wheelRadiusMaxVelocity = 0.25;
    public static final double wheelRadiusRampRate = 0.05;
  }

  private DriveConstants() {}

  public record DriveConfig(
      CANBus canBus,
      int pigeonId,
      Pigeon2Configuration pigeonConfig,
      double bumperLengthX,
      double bumperWidthY,
      double trackWidthX,
      double trackWidthY,
      LinearVelocity maxLinearSpeed,
      double robotMassKg,
      double robotMoi,
      double wheelCOF,
      DriveModuleConfig[] moduleConfigs) {
    public DriveConfig {
      moduleConfigs = moduleConfigs.clone();
    }

    @Override
    public DriveModuleConfig[] moduleConfigs() {
      return moduleConfigs.clone();
    }

    public double odometryFrequency() {
      return canBus.isNetworkFD() ? 250.0 : 100.0;
    }

    public double driveBaseRadius() {
      return Math.hypot(trackWidthX / 2.0, trackWidthY / 2.0);
    }

    public double maxAngularSpeed() {
      return maxLinearSpeed.in(MetersPerSecond) / driveBaseRadius();
    }

    public Translation2d[] moduleTranslations() {
      Translation2d[] translations = new Translation2d[moduleConfigs.length];
      for (int i = 0; i < moduleConfigs.length; i++) {
        translations[i] = moduleConfigs[i].location();
      }
      return translations;
    }

    public DriveModuleConfig frontLeft() {
      return moduleConfigs[0];
    }

    public DriveModuleConfig frontRight() {
      return moduleConfigs[1];
    }

    public DriveModuleConfig backLeft() {
      return moduleConfigs[2];
    }

    public DriveModuleConfig backRight() {
      return moduleConfigs[3];
    }
  }

  public record DriveModuleConfig(
      int driveMotorId,
      int turnMotorId,
      int encoderId,
      double encoderOffsetRotations,
      Translation2d location,
      boolean driveMotorInverted,
      boolean turnMotorInverted,
      boolean encoderInverted,
      double driveMotorGearRatio,
      double turnMotorGearRatio,
      double wheelRadiusMeters,
      double slipCurrentAmps,
      double turnCurrentLimitAmps,
      double driveInertia,
      double turnInertia,
      Slot0Configs driveGains,
      Slot0Configs turnGains,
      ClosedLoopOutputType driveClosedLoopOutput,
      ClosedLoopOutputType turnClosedLoopOutput) {}
}
