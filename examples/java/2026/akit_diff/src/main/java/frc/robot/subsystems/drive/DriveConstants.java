// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

public class DriveConstants {
  public static final double maxSpeedMetersPerSec = 4.0;
  public static final double trackWidth = Units.inchesToMeters(26.0);

  // Device CAN IDs
  public static final int pigeonCanId = 9;
  public static final int leftLeaderCanId = 1;
  public static final int leftFollowerCanId = 2;
  public static final int rightLeaderCanId = 3;
  public static final int rightFollowerCanId = 4;

  // Motor configuration
  public static final int currentLimit = 60;
  public static final double wheelRadiusMeters = Units.inchesToMeters(3.0);
  public static final double motorReduction = 10.71;
  public static final boolean leftInverted = false;
  public static final boolean rightInverted = true;
  public static final DCMotor gearbox = DCMotor.getCIM(2);

  // Velocity PID configuration
  public static final double realKp = 0.0;
  public static final double realKd = 0.0;
  public static final double realKs = 0.0;
  public static final double realKv = 0.1;

  public static final double simKp = 0.05;
  public static final double simKd = 0.0;
  public static final double simKs = 0.0;
  public static final double simKv = 0.227;

  // Tempo configuration
  public static final double robotMassKg = 74.088;
  public static final double wheelCOF = 1.2;
  public static final double robotSizeMeters = 0.9; // Including bumpers
  public static final TankSideConfigs tempoSideConfig =
      new TankSideConfigs()
          .motor(DCMotor.getCIM(1))
          .motorCount(2)
          .ratio(motorReduction)
          .wheelRadius(wheelRadiusMeters)
          .statorCurrentLimit(currentLimit);
  public static final TempoConfig tempoConfig =
      new TempoConfig()
          .withTank(
              new TankConfigs()
                  .left(tempoSideConfig)
                  .right(tempoSideConfig)
                  .topSpeed(maxSpeedMetersPerSec)
                  .trackWidth(trackWidth)
                  .cof(wheelCOF))
          .withMass(robotMassKg)
          .withFootprint(RobotFootprint.square(robotSizeMeters));
}
