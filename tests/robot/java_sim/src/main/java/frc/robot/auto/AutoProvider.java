// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto;

import com.tempo.Auto;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.Map;

/**
 * one source of autonomous routines.
 *
 * <p>each {@code auto/<provider>} package supplies exactly one implementation and keeps that
 * vendor's imports to itself; nothing outside {@code auto.pathplanner} imports PathPlanner, nothing
 * outside {@code auto.tempo} imports Tempo's routines. {@link AutoSelector} registers whichever
 * providers RobotContainer hands it on one Tempo chooser, so adding or dropping a provider is one
 * line at the call site.
 */
public interface AutoProvider {

  /** short label for this provider, used to prefix its routines on the chooser. */
  String name();

  /** Routine label to command, in the order they should appear. */
  Map<String, Command> routines();

  /** Routine label to auto, in the order they should appear on the chooser. */
  Map<String, Auto> autos();
}
