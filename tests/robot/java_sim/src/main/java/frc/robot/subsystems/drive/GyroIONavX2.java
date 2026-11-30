// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.odometry.GenericOdometryThread;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.util.Queue;

/**
 * IO implementation for NavX/NavX2 using the legacy Studica AHRS API.
 *
 * <p>the NavX2 library conflicts with the NavX3 StudicaLib vendordep, so this class uses reflection
 * to keep the base project buildable when only NavX3 support is installed.
 */
public class GyroIONavX2 implements GyroIO {
  private static final String mxpSpiComType = "kMXP_SPI";

  private final Object navX;
  private final Method isConnected;
  private final Method getAngle;
  private final Method getPitch;
  private final Method getRoll;
  private final Method getRawGyroX;
  private final Method getRawGyroY;
  private final Method getRawGyroZ;

  private final Queue<Double> yawTimestampQueue;
  private final Queue<Double> yawPositionQueue;

  public GyroIONavX2() {
    this(mxpSpiComType, navX2UpdateRateHz());
  }

  @SuppressWarnings({"unchecked"})
  public GyroIONavX2(String comTypeName, int updateRateHz) {
    try {
      Class<?> ahrsClass = Class.forName("com.studica.frc.AHRS");
      Class<?> comTypeClass = Class.forName("com.studica.frc.AHRS$NavXComType");
      Object comType = Enum.valueOf(comTypeClass.asSubclass(Enum.class), comTypeName);

      navX = ahrsClass.getConstructor(comTypeClass, int.class).newInstance(comType, updateRateHz);
      isConnected = ahrsClass.getMethod("isConnected");
      getAngle = ahrsClass.getMethod("getAngle");
      getPitch = ahrsClass.getMethod("getPitch");
      getRoll = ahrsClass.getMethod("getRoll");
      getRawGyroX = ahrsClass.getMethod("getRawGyroX");
      getRawGyroY = ahrsClass.getMethod("getRawGyroY");
      getRawGyroZ = ahrsClass.getMethod("getRawGyroZ");
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException(
          "GyroIONavX2 requires the legacy Studica/NavX2 vendordep that provides "
              + "com.studica.frc.AHRS. The installed StudicaLib vendordep only provides NavX3.",
          e);
    }

    yawTimestampQueue = GenericOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue =
        GenericOdometryThread.getInstance().registerSignal(() -> readDouble(getAngle));
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = readBoolean(isConnected);
    inputs.yawPosition = Rotation2d.fromDegrees(-readDouble(getAngle));
    inputs.yawVelocityRadPerSec = Units.degreesToRadians(-readDouble(getRawGyroZ));
    inputs.pitchPosition = Rotation2d.fromDegrees(readDouble(getPitch));
    inputs.pitchVelocityRadPerSec = Units.degreesToRadians(readDouble(getRawGyroY));
    inputs.rollPosition = Rotation2d.fromDegrees(readDouble(getRoll));
    inputs.rollVelocityRadPerSec = Units.degreesToRadians(readDouble(getRawGyroX));

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(-value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }

  private static int navX2UpdateRateHz() {
    return Math.max(4, Math.min(200, (int) Math.round(DriveConstants.odometryFrequency)));
  }

  private double readDouble(Method method) {
    try {
      return ((Number) method.invoke(navX)).doubleValue();
    } catch (IllegalAccessException | InvocationTargetException e) {
      return 0.0;
    }
  }

  private boolean readBoolean(Method method) {
    try {
      return (boolean) method.invoke(navX);
    } catch (IllegalAccessException | InvocationTargetException e) {
      return false;
    }
  }
}
