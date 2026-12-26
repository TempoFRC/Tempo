// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.commands;

import com.tempo.Alliance;
import com.tempo.Composer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import first.robot.subsystems.ExampleSubsystem;

public final class Autos {
  /** Example static factory for an autonomous command. */
  public static Command exampleAuto(ExampleSubsystem subsystem) {
    return Commands.sequence(subsystem.exampleMethodCommand(), new ExampleCommand(subsystem));
  }

  /**
   * Example Tempo path for the blue alliance, mirrored on red: from behind the starting line, back
   * through the alliance zone toward the alliance wall and across to the right side. Coordinates are WPILib's, from the field center with +x toward blue.
   */
  public static Composer examplePath() {
    return Composer.named("Example path")
        .startAt(new Pose2d(4.87, -1.97, Rotation2d.ZERO))
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true)
        .to(5.77, -1.47, Rotation2d.ZERO)
        .to(5.77, 1.53, Rotation2d.ZERO);
  }

  private Autos() {
    throw new UnsupportedOperationException("This is a utility class!");
  }
}
