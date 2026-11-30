// Axis alignment against the other waypoints, and the guide lines that name
// the alignment. Every snap returns the reference point it locked onto, so
// the canvas can draw the guide that explains the shift.

export interface SnapCandidate {
  x: number;
  y: number;
}

export interface SnapGuide {
  /** constant-x (vertical) or constant-y (horizontal) alignment line. */
  axis: "x" | "y";
  /** field coordinate of the line. */
  at: number;
  /** the other point the line runs through, so the canvas can bracket it. */
  throughX: number;
  throughY: number;
  /** set when the guide is a field line, which has no point to bracket. */
  line?: true;
}

/** a field line a drag can align with: constant x (vertical) or constant y (horizontal). */
export interface SnapLine {
  axis: "x" | "y";
  at: number;
}

export interface SnapResult {
  x: number;
  y: number;
  guides: SnapGuide[];
}

/** snap threshold in metres: the largest offset that still counts as aligned. */
export const SNAP_TOLERANCE_M = 0.12;

/**
 * snap `(x, y)` to share an axis with any candidate point, or to lie on one
 * of `lines`.
 * X and Y snap independently, so a drag can lock to one axis or land on a
 * true intersection of two different references.
 */
export function snapToCandidates(
  x: number,
  y: number,
  candidates: readonly SnapCandidate[],
  tolerance = SNAP_TOLERANCE_M,
  lines: readonly SnapLine[] = [],
): SnapResult {
  let outX = x;
  let outY = y;
  let bestDx = tolerance;
  let bestDy = tolerance;
  let guideX: SnapGuide | null = null;
  let guideY: SnapGuide | null = null;

  for (const c of candidates) {
    const dx = Math.abs(c.x - x);
    if (dx < bestDx) {
      bestDx = dx;
      outX = c.x;
      guideX = { axis: "x", at: c.x, throughX: c.x, throughY: c.y };
    }
    const dy = Math.abs(c.y - y);
    if (dy < bestDy) {
      bestDy = dy;
      outY = c.y;
      guideY = { axis: "y", at: c.y, throughX: c.x, throughY: c.y };
    }
  }

  // a point wins a tie with a line, so the guide names the position it matches.
  for (const line of lines) {
    if (line.axis === "x" && Math.abs(line.at - x) < bestDx) {
      bestDx = Math.abs(line.at - x);
      outX = line.at;
      guideX = { axis: "x", at: line.at, throughX: line.at, throughY: y, line: true };
    } else if (line.axis === "y" && Math.abs(line.at - y) < bestDy) {
      bestDy = Math.abs(line.at - y);
      outY = line.at;
      guideY = { axis: "y", at: line.at, throughX: x, throughY: line.at, line: true };
    }
  }

  const guides: SnapGuide[] = [];
  if (guideX) guides.push(guideX);
  if (guideY) guides.push(guideY);
  return { x: outX, y: outY, guides };
}

/**
 * whether a drag should snap. The Ctrl/Cmd key inverts the standing setting,
 * so the one modifier both enables and suppresses snapping
 * (PathPlanner's `shouldSnap = setting ^ ctrlHeld`).
 */
export function shouldSnap(setting: boolean, modifierHeld: boolean): boolean {
  return setting !== modifierHeld;
}
