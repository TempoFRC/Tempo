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
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveConfig;
import frc.robot.subsystems.drive.constants.DriveConstants.DriveModuleConfig;

public class PracDriveConstants {
  private static final CANBus canBus = CANBus.roboRIO();
  private static final int pigeonId = 0;
  private static final Pigeon2Configuration pigeonConfig = new Pigeon2Configuration();

  private static final double trackWidthX = Units.inchesToMeters(27.5);
  private static final double trackWidthY = Units.inchesToMeters(27.5);
  private static final double bumperThicknessMeters = Units.inchesToMeters(3.5);
  private static final double bumperLengthX = trackWidthX + 2.0 * bumperThicknessMeters;
  private static final double bumperWidthY = trackWidthY + 2.0 * bumperThicknessMeters;
  private static final double maxLinearSpeedMetersPerSec = 4.5;
  private static final double robotMassKg = Units.lbsToKilograms(135.0);
  private static final double robotMoi = 6.883;
  private static final double wheelCOF = 2.0;

  private static final double wheelRadiusMeters = Units.inchesToMeters(2.25);
  private static final double driveMotorGearRatio = 6.75;
  private static final double turnMotorGearRatio = 12.8;
  private static final double slipCurrentAmps = 80.0;
  private static final double turnCurrentLimitAmps = 40.0;
  private static final double driveInertia = 0.025;
  private static final double turnInertia = 0.004;
  private static final ClosedLoopOutputType driveClosedLoopOutput = ClosedLoopOutputType.Voltage;
  private static final ClosedLoopOutputType turnClosedLoopOutput = ClosedLoopOutputType.Voltage;

  private static final Translation2d[] moduleTranslations = {
    new Translation2d(trackWidthX / 2.0, trackWidthY / 2.0),
    new Translation2d(trackWidthX / 2.0, -trackWidthY / 2.0),
    new Translation2d(-trackWidthX / 2.0, trackWidthY / 2.0),
    new Translation2d(-trackWidthX / 2.0, -trackWidthY / 2.0)
  };

  private static final DriveModuleConfig frontLeft =
      new DriveModuleConfig(
          1,
          2,
          3,
          0.0,
          moduleTranslations[0],
          false,
          false,
          false,
          driveMotorGearRatio,
          turnMotorGearRatio,
          wheelRadiusMeters,
          slipCurrentAmps,
          turnCurrentLimitAmps,
          driveInertia,
          turnInertia,
          new Slot0Configs(),
          new Slot0Configs(),
          driveClosedLoopOutput,
          turnClosedLoopOutput);
  private static final DriveModuleConfig frontRight =
      new DriveModuleConfig(
          4,
          5,
          6,
          0.0,
          moduleTranslations[1],
          false,
          false,
          false,
          driveMotorGearRatio,
          turnMotorGearRatio,
          wheelRadiusMeters,
          slipCurrentAmps,
          turnCurrentLimitAmps,
          driveInertia,
          turnInertia,
          new Slot0Configs(),
          new Slot0Configs(),
          driveClosedLoopOutput,
          turnClosedLoopOutput);
  private static final DriveModuleConfig backLeft =
      new DriveModuleConfig(
          7,
          8,
          9,
          0.0,
          moduleTranslations[2],
          false,
          false,
          false,
          driveMotorGearRatio,
          turnMotorGearRatio,
          wheelRadiusMeters,
          slipCurrentAmps,
          turnCurrentLimitAmps,
          driveInertia,
          turnInertia,
          new Slot0Configs(),
          new Slot0Configs(),
          driveClosedLoopOutput,
          turnClosedLoopOutput);
  private static final DriveModuleConfig backRight =
      new DriveModuleConfig(
          10,
          11,
          12,
          0.0,
          moduleTranslations[3],
          false,
          false,
          false,
          driveMotorGearRatio,
          turnMotorGearRatio,
          wheelRadiusMeters,
          slipCurrentAmps,
          turnCurrentLimitAmps,
          driveInertia,
          turnInertia,
          new Slot0Configs(),
          new Slot0Configs(),
          driveClosedLoopOutput,
          turnClosedLoopOutput);

  private static final DriveModuleConfig[] moduleConfigs = {
    frontLeft, frontRight, backLeft, backRight
  };

  public static final DriveConfig config =
      new DriveConfig(
          canBus,
          pigeonId,
          pigeonConfig,
          bumperLengthX,
          bumperWidthY,
          trackWidthX,
          trackWidthY,
          MetersPerSecond.of(maxLinearSpeedMetersPerSec),
          robotMassKg,
          robotMoi,
          wheelCOF,
          moduleConfigs);

  private PracDriveConstants() {}
}
