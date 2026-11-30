// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import edu.wpi.first.wpilibj.Timer;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

/** Utility class for logging code execution times. */
public class LoggedTracer {
  private LoggedTracer() {}

  private static double startTime = -1.0;
  private static final Map<String, String> keyCache = new HashMap<>();

  /** reset the clock. */
  public static void reset() {
    startTime = Timer.getFPGATimestamp();
  }

  /** save the time elapsed since the last reset or record. */
  public static void record(String epochName) {
    double now = Timer.getFPGATimestamp();
    String key = keyCache.computeIfAbsent(epochName, n -> "LoggedTracer/" + n + "MS");
    Logger.recordOutput(key, (now - startTime) * 1000.0);
    startTime = now;
  }
}
