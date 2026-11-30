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
   * through the alliance zone toward the alliance wall and across to the right side.
   */
  public static Composer examplePath() {
    return Composer.named("Example path")
        .startAt(new Pose2d(3.4, 6.0, Rotation2d.fromDegrees(180)))
        .originAlliance(Alliance.BLUE)
        .resetOdometry(true)
        .to(2.5, 5.5, Rotation2d.fromDegrees(180))
        .to(2.5, 2.5, Rotation2d.fromDegrees(180));
  }

  private Autos() {
    throw new UnsupportedOperationException("This is a utility class!");
  }
}
