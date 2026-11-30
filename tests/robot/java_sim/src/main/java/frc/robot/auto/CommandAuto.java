// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto;

import com.tempo.Auto;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * a routine Tempo did not build, as an {@link Auto}, so it shares the Tempo chooser. Tempo has
 * nothing to pre-plan for it. This robot schedules its autos, so {@link #start()} schedules too.
 */
public final class CommandAuto implements Auto {
  private final Command command;

  public CommandAuto(Command command) {
    this.command = command;
  }

  @Override
  public void schedule() {
    CommandScheduler.getInstance().schedule(command);
  }

  @Override
  public void start() {
    schedule();
  }

  @Override
  public boolean isFinished() {
    return !command.isScheduled();
  }

  @Override
  public void cancel() {
    command.cancel();
  }

  @Override
  public void warmup() {}
}
