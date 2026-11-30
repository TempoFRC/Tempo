// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto.pathplanner;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.tempo.Auto;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.AutoProvider;
import frc.robot.auto.CommandAuto;
import java.util.LinkedHashMap;
import java.util.Map;

/** every {@code .auto} file under {@code deploy/pathplanner/autos}, offered to the selector. */
public class PathPlannerRoutines implements AutoProvider {

  @Override
  public String name() {
    return "PathPlanner";
  }

  @Override
  public Map<String, Command> routines() {
    Map<String, Command> routines = new LinkedHashMap<>();
    for (String auto : AutoBuilder.getAllAutoNames()) {
      routines.put(auto, new PathPlannerAuto(auto));
    }
    return routines;
  }

  @Override
  public Map<String, Auto> autos() {
    Map<String, Auto> autos = new LinkedHashMap<>();
    routines().forEach((label, command) -> autos.put(label, new CommandAuto(command)));
    return autos;
  }
}
