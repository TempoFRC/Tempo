// Leaf steps share their numbers and colors across the list, field and timeline.
// Driving steps follow route order; command colors follow command identity.
import { commandColor } from "../bindings/commandColor";
import { innerNodes, type SetlistNode } from "./tree";
import { firstAutoPath, type AutoFrameLookups } from "../../planner/allianceFrame";
import { activeTheme } from "../colors/colorStore";
import { DEFAULT_THEME } from "../colors/theme";

/**
 * the default theme's colors of the steps that drive, the first for the
 * starting route and the other three in turn after it. Every pair, and each
 * against STEP_NEUTRAL, stays at least 15 CIEDE2000 apart in normal vision
 * and under simulated protanopia, deuteranopia and tritanopia (Machado 2009,
 * full severity), and each keeps 25 degrees of hue and 15 CIEDE2000 from the
 * hues the editor gives a meaning (trajectory blue, robot orange, success
 * green, obstacle red, command purple, rotation teal, selection gold);
 * stepStyle.test.ts checks all of it, and the other colour presets keep the
 * same rules for their own colour vision (features/colors/presetRules.test.ts).
 * Those limits leave room for four colors. A hovered, focused or selected
 * route also shows its step's number on the field, in a dot of its color
 * (canvas/stepMarkerArt.ts), so a color that comes back is still told apart
 * without color. Every drawing reads the active theme's colours (StepPalette).
 */
export const STEP_PALETTE: readonly string[] = DEFAULT_THEME.steps;

/** A wait or an auto without a drive, in the default theme. */
export const STEP_NEUTRAL = DEFAULT_THEME.stepNeutral;

/** Theme colors for ordered drives, command identities, and neutral steps. */
export interface StepPalette { readonly steps: readonly string[]; readonly stepNeutral: string; readonly commandMark?: string }

export interface StepStyle {
  readonly number: number;
  readonly color: string;
}

export interface StepStyles {
  /** every leaf step and every Check, keyed by node id. Groups have no entry. */
  readonly byId: ReadonlyMap<string, StepStyle>;
  /** leaf step and Check ids in list order. */
  readonly order: readonly string[];
}

/** the color of the k-th driving step (0-based) that is not the starting route. */
function otherStepColor(k: number, palette: StepPalette): string {
  return palette.steps[1 + (k % (palette.steps.length - 1))];
}

/**
 * whether a leaf step drives the robot along a route the field draws: a path
 * drive, or an auto that runs one. An auto that runs itself is not entered
 * again.
 */
export function drivesRoute(node: SetlistNode, setlistRoot: (id: string) => SetlistNode | undefined = () => undefined,
  open: ReadonlySet<string> = new Set()): boolean {
  switch (node.kind) {
    case "composer": case "to": return true;
    case "setlist": {
      const nested = open.has(node.setlistId) ? undefined : setlistRoot(node.setlistId);
      return nested != null && drivesRoute(nested, setlistRoot, new Set(open).add(node.setlistId));
    }
    case "group": case "check": return innerNodes(node).some((child) => drivesRoute(child, setlistRoot, open));
    default: return false;
  }
}

/**
 * `startStepId` is the step that runs the auto's first route (startingStepId);
 * without it the first drive step in list order stands in. `setlistRoot`
 * reads an auto a step runs, to tell whether that step drives.
 */
export function stepStyles(root: SetlistNode, startStepId: string | null = firstDriveStepId(root),
  setlistRoot: (id: string) => SetlistNode | undefined = () => undefined, palette: StepPalette = activeTheme()): StepStyles {
  const byId = new Map<string, StepStyle>();
  const order: string[] = [];
  const first = startStepId;
  let others = 0;
  // the number the next step takes. A Check takes one, and both of its sides
  // go on from it, so the steps that run in the same place share a number; the
  // steps after the Check go on after its longer side.
  let next = 1;
  const visit = (node: SetlistNode) => {
    if (node.kind === "group") { node.children.forEach(visit); return; }
    order.push(node.id);
    if (node.kind === "check") {
      byId.set(node.id, { number: next++, color: palette.stepNeutral });
      const from = next;
      let after = from;
      for (const side of innerNodes(node)) {
        next = from;
        visit(side);
        after = Math.max(after, next);
      }
      next = after;
      return;
    }
    const color = node.kind === "command" ? commandColor(node.commandId, palette)
      : node.id === first ? palette.steps[0]
      : drivesRoute(node, setlistRoot) ? otherStepColor(others++, palette) : palette.stepNeutral;
    byId.set(node.id, { number: next++, color });
  };
  visit(root);
  return { byId, order };
}

/** the open auto's step styles, its starting route found as the start spot is (startingStepId). */
export function autoStepStyles(root: SetlistNode, lookups: AutoFrameLookups, palette: StepPalette = activeTheme()): StepStyles {
  return stepStyles(root, startingStepId(root, lookups), lookups.setlistRoot, palette);
}

/**
 * the step whose route starts the auto: the step in this auto that holds the
 * path firstAutoPath picks, whose start is the start spot, which may be a step
 * running another auto. Paths with fewer than two waypoints are passed over,
 * as they are there.
 */
export function startingStepId(root: SetlistNode, lookups: AutoFrameLookups): string | null {
  let found: string | null = null;
  const visit = (node: SetlistNode): boolean => {
    if (node.kind === "group" || node.kind === "check") return innerNodes(node).some(visit);
    if (node.kind !== "composer" && node.kind !== "setlist") return false;
    if (!firstAutoPath(node, lookups)) return false;
    found = node.id;
    return true;
  };
  visit(root);
  return found;
}

/** the first drive step in list order. */
export function firstDriveStepId(root: SetlistNode): string | null {
  if (root.kind === "composer" || root.kind === "to") return root.id;
  for (const child of innerNodes(root)) {
    const found = firstDriveStepId(child);
    if (found) return found;
  }
  return null;
}

/**
 * the ring around a hovered step: the step's own color, drawn outside a dark
 * gap so it reads around a route, a dot or a bar of the same color. A shade of
 * the color would land on another step's color in a palette this close (a
 * darker lime is the olive, a lighter olive the lime), and the step's own color
 * never reads as another step's. A color that does not parse is ringed in
 * the theme's neutral. The selected step's ring is white.
 */
export function hoverRingColor(color: string, palette: StepPalette = activeTheme()): string {
  return /^#[0-9a-f]{6}$/i.test(color) ? color.toLowerCase() : palette.stepNeutral;
}
