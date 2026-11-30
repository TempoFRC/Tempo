// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.odometry;

import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.Map;

public final class OdometryThreads {
  private static final Map<Object, Runnable> registeredThreads = new IdentityHashMap<>();

  private OdometryThreads() {}

  static synchronized void register(Object thread, Runnable starter) {
    registeredThreads.putIfAbsent(thread, starter);
  }

  public static synchronized void startRegistered() {
    for (var starter : new ArrayList<>(registeredThreads.values())) {
      starter.run();
    }
  }
}
