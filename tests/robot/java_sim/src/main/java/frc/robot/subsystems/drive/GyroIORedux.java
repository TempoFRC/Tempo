// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import com.reduxrobotics.sensors.canandgyro.Canandgyro;
import com.reduxrobotics.sensors.canandgyro.CanandgyroSettings;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.odometry.GenericOdometryThread;
import java.util.Queue;

/** IO implementation for Redux Canandgyro. */
public class GyroIORedux implements GyroIO {
  private static final int canandgyroDeviceId = 30;

  private final Canandgyro gyro;
  private final Queue<Double> yawTimestampQueue;
  private final Queue<Double> yawPositionQueue;

  public GyroIORedux() {
    this(canandgyroDeviceId);
  }

  public GyroIORedux(int deviceId) {
    gyro = new Canandgyro(deviceId);

    CanandgyroSettings settings =
        new CanandgyroSettings()
            .setYawFramePeriod(1.0 / DriveConstants.odometryFrequency)
            .setAngularPositionFramePeriod(0.02)
            .setAngularVelocityFramePeriod(0.02)
            .setAccelerationFramePeriod(0.0);
    gyro.setSettings(settings, 0.25, 5);
    gyro.setYaw(0.0);
    gyro.clearStickyFaults();

    yawTimestampQueue = GenericOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue = GenericOdometryThread.getInstance().registerSignal(gyro::getYaw);
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = gyro.isConnected();
    inputs.yawPosition = Rotation2d.fromRotations(gyro.getYaw());
    inputs.yawVelocityRadPerSec = Units.rotationsToRadians(gyro.getAngularVelocityYaw());
    inputs.pitchPosition = Rotation2d.fromRotations(gyro.getPitch());
    inputs.pitchVelocityRadPerSec = Units.rotationsToRadians(gyro.getAngularVelocityPitch());
    inputs.rollPosition = Rotation2d.fromRotations(gyro.getRoll());
    inputs.rollVelocityRadPerSec = Units.rotationsToRadians(gyro.getAngularVelocityRoll());

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromRotations(value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }
}
