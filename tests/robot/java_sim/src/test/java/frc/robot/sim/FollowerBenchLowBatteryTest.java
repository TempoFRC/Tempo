// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

/** a 9 V bus: less acceleration and a lower top speed than the plan assumes. */
class FollowerBenchLowBatteryTest extends FollowerBench {
  @Override
  Condition condition() {
    return new Condition("lowbatt", 0, 0.0, 0.0, 0.0, 9.0, 0.0);
  }
}
