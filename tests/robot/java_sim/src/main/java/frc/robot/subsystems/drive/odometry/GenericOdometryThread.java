// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive.odometry;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.constants.DriveConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.function.DoubleSupplier;

/** shared odometry sampler for timestamped plain DoubleSupplier values. */
public class GenericOdometryThread {
  private final List<DoubleSupplier> signals = new ArrayList<>();
  private final List<Queue<Double>> signalQueues = new ArrayList<>();
  private final List<Queue<Double>> timestampQueues = new ArrayList<>();

  private static GenericOdometryThread instance = null;
  private final Notifier notifier = new Notifier(this::run);
  private boolean started = false;

  public static GenericOdometryThread getInstance() {
    if (instance == null) {
      instance = new GenericOdometryThread();
    }
    return instance;
  }

  private GenericOdometryThread() {
    notifier.setName("GenericOdometryThread");
  }

  public synchronized void start() {
    if (started || timestampQueues.size() == 0) return;
    started = true;
    notifier.startPeriodic(1.0 / DriveConstants.odometryFrequency);
  }

  /** registers a signal to be read from the thread. */
  public Queue<Double> registerSignal(DoubleSupplier signal) {
    Queue<Double> queue = new ArrayBlockingQueue<>(20);
    Drive.odometryLock.lock();
    try {
      signals.add(signal);
      signalQueues.add(queue);
      OdometryThreads.register(this, this::start);
    } finally {
      Drive.odometryLock.unlock();
    }
    return queue;
  }

  /** returns a new queue that returns timestamp values for each sample. */
  public Queue<Double> makeTimestampQueue() {
    Queue<Double> queue = new ArrayBlockingQueue<>(20);
    Drive.odometryLock.lock();
    try {
      timestampQueues.add(queue);
    } finally {
      Drive.odometryLock.unlock();
    }
    return queue;
  }

  private void run() {
    Drive.odometryLock.lock();
    try {
      double timestamp = RobotController.getFPGATime() / 1e6;

      for (int i = 0; i < signals.size(); i++) {
        signalQueues.get(i).offer(signals.get(i).getAsDouble());
      }
      for (int i = 0; i < timestampQueues.size(); i++) {
        timestampQueues.get(i).offer(timestamp);
      }
    } finally {
      Drive.odometryLock.unlock();
    }
  }
}
