// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.sim;

/** the follower reads its pose with 2 cm and 1 degree of white noise per loop. */
class FollowerBenchNoiseTest extends FollowerBench {
  @Override
  Condition condition() {
    return new Condition("noise", 0, 0.02, Math.toRadians(1.0), 0.0, 12.0, 0.0);
  }
}
