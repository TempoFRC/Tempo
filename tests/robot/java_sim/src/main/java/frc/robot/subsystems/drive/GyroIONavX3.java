// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.studica.frc.Navx;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.odometry.GenericOdometryThread;
import java.util.Queue;

/** IO implementation for Studica NavX3. */
public class GyroIONavX3 implements GyroIO {
  private static final int navXDeviceId = 0;

  private final Navx navX;
  private final Queue<Double> yawTimestampQueue;
  private final Queue<Double> yawPositionQueue;

  public GyroIONavX3() {
    this(navXDeviceId);
  }

  public GyroIONavX3(int deviceId) {
    this(deviceId, navX3UpdateRateHz());
  }

  public GyroIONavX3(int deviceId, int updateRateHz) {
    navX = new Navx(deviceId, updateRateHz);
    navX.enableOptionalMessages(true, true, false, false, false, true, true, false, false, false);
    navX.resetYaw();

    yawTimestampQueue = GenericOdometryThread.getInstance().makeTimestampQueue();
    yawPositionQueue =
        GenericOdometryThread.getInstance().registerSignal(() -> navX.getAngle().in(Degrees));
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    double angleDegrees = navX.getAngle().in(Degrees);
    var angularVelocity = navX.getAngularVel();

    inputs.connected = !Double.isNaN(angleDegrees);
    inputs.yawPosition = Rotation2d.fromDegrees(-angleDegrees);
    inputs.yawVelocityRadPerSec = -angularVelocity[2].in(RadiansPerSecond);
    inputs.pitchPosition = Rotation2d.fromDegrees(navX.getPitch().in(Degrees));
    inputs.pitchVelocityRadPerSec = angularVelocity[1].in(RadiansPerSecond);
    inputs.rollPosition = Rotation2d.fromDegrees(navX.getRoll().in(Degrees));
    inputs.rollVelocityRadPerSec = angularVelocity[0].in(RadiansPerSecond);

    inputs.odometryYawTimestamps =
        yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryYawPositions =
        yawPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromDegrees(-value))
            .toArray(Rotation2d[]::new);
    yawTimestampQueue.clear();
    yawPositionQueue.clear();
  }

  private static int navX3UpdateRateHz() {
    return Math.max(1, Math.min(1000, (int) Math.round(DriveConstants.odometryFrequency)));
  }
}
