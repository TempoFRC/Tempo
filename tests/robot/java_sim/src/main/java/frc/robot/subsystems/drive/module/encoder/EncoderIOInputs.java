// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.encoder;

import edu.wpi.first.math.geometry.Rotation2d;

public class EncoderIOInputs {
  public boolean connected = false;
  public Rotation2d absolutePosition = Rotation2d.kZero;
  public Rotation2d position = Rotation2d.kZero;
  public double velocityRadPerSec = 0.0;
}
