// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto;

import com.tempo.Auto;
import com.tempo.TempoAutos;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;

/**
 * the one autonomous chooser: Tempo's, holding every provider's routines, logged through
 * AdvantageKit.
 *
 * <p>Options are labelled {@code "<provider>: <routine>"} so several providers can offer a routine
 * of the same name. There is no default: with nothing selected the robot sits still rather than
 * running someone else's auto. Tempo pre-plans the selected routine while disabled, the {@code
 * AutoByName} override included.
 */
public class AutoSelector {
  private final LoggedDashboardChooser<Auto> chooser;

  /**
   * Dashboard-independent selection: type an option's exact label (e.g. {@code Tempo: Hub Backout})
   * into {@code SmartDashboard/AutoByName} with any NT tool and it overrides the chooser. Added
   * 2026-08-14 after Elastic's chooser widget failed to publish selections ("selected value has not
   * been published to network tables"); every enable silently ran None. This path needs only a raw
   * NT string write, which AdvantageScope and Elastic's NT tree editor can both do even when the
   * chooser widget is broken.
   */
  private final LoggedNetworkString byName =
      new LoggedNetworkString("/SmartDashboard/AutoByName", "");

  public AutoSelector(AutoProvider... providers) {
    for (AutoProvider provider : providers) {
      provider
          .autos()
          .forEach((label, auto) -> TempoAutos.register(provider.name() + ": " + label, auto));
    }
    // AdvantageKit copies the options and serves the selection itself, so Tempo follows what
    // this selector answers rather than the chooser it wraps.
    chooser = new LoggedDashboardChooser<>("Auto", TempoAutos.chooser());
    TempoAutos.prePlan(this::selected);
  }

  /** the selected routine, or null when nothing is selected. */
  public Auto get() {
    String override = byName.get();
    if (override != null && !override.isBlank()) {
      Auto named = TempoAutos.get(override.trim());
      if (named != null) {
        System.out.println("[AutoSelector] using AutoByName override: " + override.trim());
        return named;
      }
      System.err.println(
          "[AutoSelector] AutoByName '"
              + override.trim()
              + "' matches no option; options are: "
              + String.join(" | ", TempoAutos.names()));
    }
    return chooser.get();
  }

  /** {@link #get()} without its console lines, for pre-planning on every disabled loop. */
  private Auto selected() {
    String override = byName.get();
    if (override != null && !override.isBlank()) {
      Auto named = TempoAutos.get(override.trim());
      if (named != null) {
        return named;
      }
    }
    return chooser.get();
  }
}
