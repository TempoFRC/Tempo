// where each step of an auto shows on the field. A drive step is its planned
// route, told apart by its step color; every other leaf step is a marker, its
// kind's icon, at the robot's pose when the step starts, read from the
// playback timeline. Before the first drive runs the robot is at the start spot.
import type { AutoTimeline, DriveInterval } from "../features/autos/playbackTimeline";
import type { BarKind, LaneSchedule } from "../features/autos/timelineLanes";
import type { StepStyles } from "../features/autos/stepStyle";
import { findNode, innerNodes, type SetlistNode } from "../features/autos/tree";
import { sampleAt } from "./path/trajectory";

export interface StepMarker {
  stepId: string;
  kind: Exclude<BarKind, "drive">;
  number: number;
  color: string;
  startS: number;
  /** field metres, in the preview alliance frame. */
  x: number;
  y: number;
}

export interface Pose { x: number; y: number; headingRad: number }

export interface StartSpot extends Pose {
  /** the drive the start spot comes from. */
  drive: DriveInterval;
}

/**
 * the start robot: the first sample of the first path's drive, where the
 * auto begins. Null until that drive is planned.
 */
export function startSpot(firstPathId: string | undefined, drives: readonly DriveInterval[]): StartSpot | null {
  const drive = firstPathId == null ? undefined : drives.find((d) => d.pathId === firstPathId);
  if (!drive || drive.plan.count === 0) return null;
  const s = sampleAt(drive.plan, 0);
  return { x: s.x, y: s.y, headingRad: s.heading, drive };
}

/** a marker for every leaf step that is not a drive, in step-number order. */
export function stepMarkers(schedule: LaneSchedule, timeline: AutoTimeline, styles: StepStyles,
  start: { x: number; y: number } | null): StepMarker[] {
  const out: StepMarker[] = [];
  for (const bar of schedule.bars) {
    const style = styles.byId.get(bar.nodeId);
    const kind = bar.kind;
    if (!style) continue;
    if (kind === "drive") continue;
    const pose = timeline.poseAt(bar.startS) ?? start;
    if (!pose) continue;
    out.push({ stepId: bar.nodeId, kind, number: style.number, color: style.color, startS: bar.startS, x: pose.x, y: pose.y });
  }
  return out.sort((a, b) => a.number - b.number);
}

/** the leaf steps under each given node; a leaf step is its own set. */
export function stepsUnder(root: SetlistNode | null | undefined, ids: readonly (string | null)[]): Set<string> {
  const out = new Set<string>();
  const visit = (node: SetlistNode) => {
    if (node.kind === "group" || node.kind === "check") innerNodes(node).forEach(visit);
    else out.add(node.id);
  };
  for (const id of ids) {
    const node = id != null && root ? findNode(root, id) : null;
    if (node) visit(node);
  }
  return out;
}

export interface Fanned {
  /** index of the point the marker's offset is measured from. */
  anchor: number;
  /** pixel offset from that point. */
  dx: number;
  dy: number;
}

/** an axis-aligned pixel rectangle. */
export interface Box { x0: number; y0: number; x1: number; y1: number }

/** markers laid out together because their points came too close. */
export interface FanCluster {
  /** the indices of its markers, in input order. */
  members: number[];
  /** the mean of its markers' points, px. */
  mean: [number, number];
  /** the middle of its laid-out grid, px. */
  center: [number, number];
  /** the grid's extent, px, a marker's half spacing out from its outer markers' centers. */
  box: Box;
  /** from the mean of its points to the nearest edge of its grid when it moved off them, px; else null. */
  leader: [number, number, number, number] | null;
}

export interface FanLayout {
  items: Fanned[];
  /** for each cluster moved off its points: from the mean of its points to the nearest edge of its grid, px. */
  leaders: [number, number, number, number][];
  clusters: FanCluster[];
}

export interface FanOptions {
  maxCols?: number;
  /** points a grid of several markers, or a moved marker, should not cover: the routes. */
  avoid?: readonly (readonly [number, number])[];
  /** boxes no marker may overlap: the start robot and its flag. */
  obstacles?: readonly Box[];
  /** the area a moved marker stays inside, px. */
  bounds?: Box;
}

/** how far out, in half-spacings beyond the first ring, a cluster looks for a clear spot. */
const RINGS = 12;
// clockwise from above, so ties settle on the same side every frame.
const DIRECTIONS = [[0, -1], [1, -1], [1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0], [-1, -1]] as const;

/**
 * spread markers so none overlap. Markers whose laid-out positions come
 * closer than `spacing` join one cluster, laid out as a grid in input order,
 * at most `maxCols` per row, centred on the mean of the cluster's points.
 * Clusters keep merging until no two markers overlap.
 *
 * A cluster then stays on its points unless it overlaps an obstacle, or, for
 * a grid of several markers, covers `avoid` points. Otherwise it moves to the
 * nearby spot, searched in rings around its points, that overlaps no obstacle
 * or other cluster, stays in bounds and covers the fewest `avoid` points; a
 * leader runs back to the points.
 */
export function fanOut(points: readonly (readonly [number, number])[], spacing: number,
  { maxCols = 7, avoid = [], obstacles = [], bounds }: FanOptions = {}): FanLayout {
  const half = spacing / 2;
  const mean = (members: readonly number[]): [number, number] => [
    members.reduce((sum, i) => sum + points[i][0], 0) / members.length,
    members.reduce((sum, i) => sum + points[i][1], 0) / members.length,
  ];
  const grid = (members: readonly number[]) => {
    const cols = Math.min(members.length, maxCols);
    return { cols, rows: Math.ceil(members.length / cols) };
  };
  const layout = (members: readonly number[], shiftX = 0, shiftY = 0): [number, number][] => {
    const [cx, cy] = mean(members);
    const { cols, rows } = grid(members);
    return members.map((_, k) => {
      const row = Math.floor(k / cols);
      const inRow = Math.min(cols, members.length - row * cols);
      const col = k - row * cols;
      return [cx + shiftX + (col - (inRow - 1) / 2) * spacing, cy + shiftY + (row - (rows - 1) / 2) * spacing];
    });
  };
  const clash = (a: readonly [number, number][], b: readonly [number, number][]) =>
    a.some(([ax, ay]) => b.some(([bx, by]) => Math.hypot(ax - bx, ay - by) < spacing - 1e-6));

  let clusters = points.map((_, i) => [i]);
  let placed = clusters.map((members) => layout(members));
  const overlapping = (): [number, number] | null => {
    for (let a = 0; a < clusters.length; a++) {
      for (let b = a + 1; b < clusters.length; b++) if (clash(placed[a], placed[b])) return [a, b];
    }
    return null;
  };
  // each merge removes a cluster, so this ends after at most n - 1 merges.
  for (let pair = overlapping(); pair; pair = overlapping()) {
    const [a, b] = pair;
    const merged = [...clusters[a], ...clusters[b]].sort((x, y) => x - y);
    clusters = clusters.filter((_, i) => i !== b).map((members, i) => i === a ? merged : members);
    placed = placed.filter((_, i) => i !== b).map((spots, i) => i === a ? layout(merged) : spots);
  }

  const covered = coverage(avoid, half);
  const blocked = (spots: readonly [number, number][]) => spots.some(([x, y]) =>
    obstacles.some((o) => x + half > o.x0 && x - half < o.x1 && y + half > o.y0 && y - half < o.y1));
  const outside = (spots: readonly [number, number][]) => bounds != null && spots.some(([x, y]) =>
    x - half < bounds.x0 || y - half < bounds.y0 || x + half > bounds.x1 || y + half > bounds.y1);

  const leaders: FanLayout["leaders"] = [];
  const leaderOf = new Map<number, [number, number, number, number]>();
  clusters.forEach((members, c) => {
    const several = members.length > 1;
    const here = several ? covered(placed[c]) : 0;
    if (!blocked(placed[c]) && here === 0) return;
    const { cols, rows } = grid(members);
    const halfW = cols * half, halfH = rows * half;
    // a blocked cluster moves whatever it covers; a clear one only for fewer covered points.
    let best: { spots: [number, number][]; score: number; ux: number; uy: number } | null = null;
    const limit = blocked(placed[c]) ? Infinity : here * spacing * 4;
    for (let ring = 0; ring <= RINGS; ring++) {
      const d = half + ring * half;
      for (const [ux, uy] of DIRECTIONS) {
        const sx = ux * (halfW + d), sy = uy * (halfH + d);
        const spots = layout(members, sx, sy);
        if (blocked(spots) || outside(spots) || placed.some((other, o) => o !== c && clash(spots, other))) continue;
        // a covered route point weighs as much as four marker widths of distance.
        const score = covered(spots) * spacing * 4 + Math.hypot(sx, sy);
        if (score < limit && score < (best?.score ?? Infinity)) best = { spots, score, ux, uy };
      }
    }
    if (!best) return;
    placed[c] = best.spots;
    const [mx, my] = mean(members);
    // the leader stops at the grid's near edge, half a marker short of it.
    const [gx, gy] = best.spots.reduce<[number, number]>((near, spot) =>
      Math.hypot(spot[0] - mx, spot[1] - my) < Math.hypot(near[0] - mx, near[1] - my) ? spot : near, best.spots[0]);
    const len = Math.hypot(gx - mx, gy - my) || 1;
    const reach = Math.max(0, len - half);
    const leader: [number, number, number, number] = [mx, my, mx + (gx - mx) / len * reach, my + (gy - my) / len * reach];
    leaders.push(leader);
    leaderOf.set(c, leader);
  });

  const items: Fanned[] = new Array(points.length);
  clusters.forEach((members, c) => {
    const anchor = members[0];
    members.forEach((index, k) => {
      items[index] = { anchor, dx: placed[c][k][0] - points[anchor][0], dy: placed[c][k][1] - points[anchor][1] };
    });
  });
  const groups: FanCluster[] = clusters.map((members, c) => {
    const xs = placed[c].map(([x]) => x), ys = placed[c].map(([, y]) => y);
    const box = { x0: Math.min(...xs) - half, y0: Math.min(...ys) - half, x1: Math.max(...xs) + half, y1: Math.max(...ys) + half };
    return { members, mean: mean(members), center: [(box.x0 + box.x1) / 2, (box.y0 + box.y1) / 2], box, leader: leaderOf.get(c) ?? null };
  });
  return { items, leaders, clusters: groups };
}

/**
 * how many of the `avoid` points a set of spots covers: the points within
 * `half` of any spot on both axes, each counted once.
 */
export function coverage(avoid: readonly (readonly [number, number])[], half: number): (spots: readonly (readonly [number, number])[]) => number {
  const index = avoidIndex(avoid, half);
  return (spots) => {
    const hit = new Set<number>();
    for (const [sx, sy] of spots) index.near(sx, sy, (i) => {
      const [x, y] = avoid[i];
      if (Math.abs(x - sx) <= half && Math.abs(y - sy) <= half) hit.add(i);
    });
    return hit.size;
  };
}

/** the avoid points by grid cell, so a spot's covered points are read from the cells around it. */
interface AvoidIndex {
  /** call `visit` with every point that could lie within half a spacing of (x, y), and some that do not. */
  near(x: number, y: number, visit: (index: number) => void): void;
}

const avoidIndexes = new WeakMap<readonly (readonly [number, number])[], { half: number; index: AvoidIndex }>();

/**
 * the points of `avoid` in square cells a little wider than `half`: a point
 * within `half` of a spot on both axes lies in the spot's cell or one of the
 * eight around it, with room left for rounding in the division. Kept per
 * point list, so a layout that reruns over the same routes indexes them once.
 */
function avoidIndex(avoid: readonly (readonly [number, number])[], half: number): AvoidIndex {
  const known = avoidIndexes.get(avoid);
  if (known && known.half === half) return known.index;
  const cell = Math.max(half, 1e-9) * (1 + 1e-6);
  // two cells that share a key only add points the caller's own test turns away.
  const key = (gx: number, gy: number) => gx * 4194304 + gy;
  const cells = new Map<number, number[]>();
  avoid.forEach(([x, y], i) => {
    const at = key(Math.floor(x / cell), Math.floor(y / cell));
    const list = cells.get(at);
    if (list) list.push(i);
    else cells.set(at, [i]);
  });
  const index: AvoidIndex = {
    near(x, y, visit) {
      const cx = Math.floor(x / cell), cy = Math.floor(y / cell);
      for (let gx = cx - 1; gx <= cx + 1; gx++) {
        for (let gy = cy - 1; gy <= cy + 1; gy++) cells.get(key(gx, gy))?.forEach(visit);
      }
    },
  };
  avoidIndexes.set(avoid, { half, index });
  return index;
}
