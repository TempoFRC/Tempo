// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.zonecontroller;

// Set-theory zone composition after FRC 4481 (CD 507296).

import edu.wpi.first.math.geometry.Translation2d;

public class CompositeZone implements Zone {

  public enum Operation {
    UNION,
    INTERSECTION,
    DIFFERENCE,
    COMPLEMENT
  }

  private final Zone a;
  private final Zone b;
  private Operation operation;

  private CompositeZone(Zone a, Zone b, Operation operation) {
    this.a = a;
    this.b = b;
    this.operation = operation;
  }

  @Override
  public boolean containsPoint(Translation2d point) {
    return switch (operation) {
      case UNION -> a.containsPoint(point) || b.containsPoint(point);
      case INTERSECTION -> a.containsPoint(point) && b.containsPoint(point);
      case DIFFERENCE -> a.containsPoint(point) && !b.containsPoint(point);
      case COMPLEMENT -> !a.containsPoint(point);
    };
  }

  /* a U B - inside A or inside B */
  public static CompositeZone union(Zone a, Zone b) {
    return new CompositeZone(a, b, Operation.UNION);
  }

  /* a ∩ B - inside A and inside B */
  public static CompositeZone intersection(Zone a, Zone b) {
    return new CompositeZone(a, b, Operation.INTERSECTION);
  }

  /* a \ B - inside A but not inside B */
  public static CompositeZone difference(Zone a, Zone b) {
    return new CompositeZone(a, b, Operation.DIFFERENCE);
  }

  /* ¬A - not inside A */
  public static CompositeZone complement(Zone a) {
    return new CompositeZone(a, null, Operation.COMPLEMENT);
  }
}
