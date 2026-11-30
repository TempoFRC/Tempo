// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.module.encoder;

import edu.wpi.first.math.geometry.Rotation2d;

public interface EncoderIO {
  default void updateInputs(EncoderIOInputs inputs) {}

  default Rotation2d getPosition() {
    return Rotation2d.kZero;
  }
}
