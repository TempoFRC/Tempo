// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

import com.tempo.GamePack;
import java.nio.file.Path;

/** Fixed field geometry for the measured simulation scenarios. */
final class SimField {
  private SimField() {}

  static GamePack pack() {
    try {
      return GamePack.load(
          Path.of("../../../tests/fixtures/planning/fields/rebuilt2026Field.toml"));
    } catch (java.io.IOException error) {
      throw new java.io.UncheckedIOException(error);
    }
  }
}
