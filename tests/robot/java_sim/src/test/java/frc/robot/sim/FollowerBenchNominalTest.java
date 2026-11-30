// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

/** the drivetrain as modeled, with no added effect. */
class FollowerBenchNominalTest extends FollowerBench {
  @Override
  Condition condition() {
    return new Condition("nominal", 0, 0.0, 0.0, 0.0, 12.0, 0.0);
  }
}
