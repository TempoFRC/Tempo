// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

/**
 * a 600 N sideways push for 0.3 s, starting halfway through the planned time, with a 15 Hz pose
 * camera so the estimate sees it.
 */
class FollowerBenchBumpTest extends FollowerBench {
  @Override
  Condition condition() {
    return new Condition("bump", 0, 0.0, 0.0, 600.0, 12.0, 15.0);
  }
}
