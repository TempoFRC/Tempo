// lane layout for the auto timeline. A sequence runs along one lane; a group
// that runs its members together stacks them on adjacent lanes for the group's
// span. Bars know their natural end so a member stopped by a race or a
// deadline can draw its stopped tail.
//
// A step with no known duration, or one a group stops before it runs, spans no
// time. Each such step takes a fixed-width slot in a gap inserted into the time
// axis at its start time, ordered as it runs, so each one keeps its own mark.
// Every lane shares the gap at a given time, which keeps the lanes aligned in
// time on either side of it.
//
// A race or deadline whose length rests on a step with no estimate has no
// known end, so a member it cuts short is marked open-ended.
//
// A Check runs the side the preview follows (LaneLook.branch, Yes when
// absent). Its other side sits on the lanes below from the same start, marked
// as the alternative; it takes no time of its own and its bars stop where the
// played side ends, so the lanes of later steps stay clear. Its naturalEndS
// keeps its own length, which the footer shows on a bar cut short.
import { isRunStep, runPathId, runPlanKey, type CheckLane, type RunStep, type SetlistGroupType, type SetlistNode } from "./tree";
import { stepEstimate, type CommandEstimates } from "./stepEstimate";

export interface LaneLook {
  pathDuration(pathId: string): number | undefined;
  autoRoot(setlistId: string): SetlistNode | undefined;
  /**
   * seconds of the connecting drive that runs right before a path step, by the
   * step and the nested-auto steps it runs inside, outermost first.
   */
  connectorDuration?(pathNodeId: string, owners: readonly string[]): number | undefined;
  /** a path step's planned length for the place it runs at inside the nested autos `owners`, where it has one. */
  placedPathDuration?(pathNodeId: string, owners: readonly string[]): number | undefined;
  /** the side of the Check `checkId` the timeline plays; Yes when absent. */
  branch?(checkId: string): CheckLane;
  /** a command's Preview estimate, for a Run step with no estimate of its own. */
  commandEstimate?: CommandEstimates;
}

/** a Check's side the timeline plays, then the other side. */
function playedSides(node: Extract<SetlistNode, { kind: "check" }>, look: LaneLook): [SetlistNode | null, SetlistNode | null] {
  return (look.branch?.(node.id) ?? "yes") === "no" ? [node.no, node.yes] : [node.yes, node.no];
}

export type BarKind = "drive" | "command" | "wait" | "auto";

export interface LaneBar {
  nodeId: string;
  kind: BarKind;
  startS: number;
  /** where the bar stops (clipped by its group). */
  endS: number;
  /** where it would have stopped on its own. > endS means it was stopped early. */
  naturalEndS: number;
  lane: number;
  /** no duration is known: a command with no estimate. */
  estimated: boolean;
  leader: boolean;
  groupId: string | null;
  /** index within the gap at startS when the bar spans no time, else null. */
  slot: number | null;
  /** cut short by a group whose own length is unknown. */
  openEnd: boolean;
  /** a Check's No side, which runs in place of the Yes side when the check does not pass. */
  alternative?: true;
}

export interface LaneGroup {
  nodeId: string;
  /** a group's rule, or "check" for the two sides of a Check. */
  type: SetlistGroupType | "check";
  startS: number;
  endS: number;
  lane: number;
  lanes: number;
  /** slot index within the gap at startS where the group begins. */
  startSlot: number;
  /** slots of the gap at endS that the group covers before it ends. */
  endSlot: number;
}

/** a run of zero-time slots inserted into the time axis at atS. */
export interface LaneGap { atS: number; slots: number }

export interface LaneSchedule { totalS: number; lanes: number; bars: LaneBar[]; groups: LaneGroup[]; gaps: LaneGap[] }

const EPS = 1e-9;

/**
 * a path drive's planned length: the plan for the place it runs at inside a
 * nested auto, else its run's own plan (runPlanKey), else its path's.
 */
function pathDuration(node: RunStep, look: LaneLook,
  owners: readonly string[] = []): number | undefined {
  return look.placedPathDuration?.(node.id, owners) ?? look.pathDuration(runPlanKey(node.id))
    ?? look.pathDuration(runPathId(node));
}

export function durationOf(node: SetlistNode, look: LaneLook, seen: Set<string> = new Set(),
  owners: readonly string[] = []): number {
  switch (node.kind) {
    case "composer": return (look.connectorDuration?.(node.id, owners) ?? 0) + (pathDuration(node, look, owners) ?? 0);
    // nothing drives to a drive-to step's start.
    case "to": return pathDuration(node, look, owners) ?? 0;
    case "wait": return node.seconds;
    case "command": return stepEstimate(node.estDurationS, node.commandId, look.commandEstimate, node.code) ?? 0;
    case "setlist": {
      if (seen.has(node.setlistId)) return 0;
      const root = look.autoRoot(node.setlistId);
      return root ? durationOf(root, look, new Set(seen).add(node.setlistId), [...owners, node.id]) : 0;
    }
    case "check": {
      const [played] = playedSides(node, look);
      return played ? durationOf(played, look, seen, owners) : 0;
    }
    case "group": {
      const ds = node.children.map((c) => durationOf(c, look, seen, owners));
      if (node.type === "sequence") return ds.reduce((a, b) => a + b, 0);
      if (node.type === "race") return ds.length ? Math.min(...ds) : 0;
      if (node.type === "deadline") return ds[0] ?? 0;
      return ds.length ? Math.max(...ds) : 0;
    }
  }
}

/** whether a node's modeled length rests on a step with no duration estimate. */
export function openEnded(node: SetlistNode, look: LaneLook, seen: Set<string> = new Set(),
  owners: readonly string[] = []): boolean {
  switch (node.kind) {
    case "composer": case "to": return pathDuration(node, look) == null;
    case "wait": return false;
    case "command": return stepEstimate(node.estDurationS, node.commandId, look.commandEstimate, node.code) == null;
    case "setlist": {
      if (seen.has(node.setlistId)) return true;
      const root = look.autoRoot(node.setlistId);
      return root ? openEnded(root, look, new Set(seen).add(node.setlistId), [...owners, node.id]) : true;
    }
    case "check": {
      const [played] = playedSides(node, look);
      return played ? openEnded(played, look, seen, owners) : false;
    }
    case "group": {
      if (node.type === "deadline") return node.children[0] ? openEnded(node.children[0], look, seen, owners) : false;
      if (node.type !== "race") return node.children.some((child) => openEnded(child, look, seen, owners));
      // an open-ended member only runs longer than modeled, so a race ends at
      // its modeled length whenever a member of known length reaches it.
      const lengths = node.children.map((child) => durationOf(child, look, seen, owners));
      const shortest = Math.min(...lengths);
      return node.children.length > 0
        && node.children.every((child, i) => lengths[i] > shortest + EPS || openEnded(child, look, seen, owners));
    }
  }
}

/** whether a leaf has no known length: a command. */
function unestimated(node: SetlistNode): boolean {
  return node.kind === "command";
}

/** how many lanes a node occupies: leaves one, a sequence its widest child, a concurrent group the sum, a Check its sides' sum. */
export function laneWidth(node: SetlistNode): number {
  if (node.kind === "check") return (node.yes ? laneWidth(node.yes) : 1) + (node.no ? laneWidth(node.no) : 0);
  if (node.kind !== "group") return 1;
  if (node.children.length === 0) return 1;
  const widths = node.children.map(laneWidth);
  return node.type === "sequence" ? Math.max(...widths) : widths.reduce((a, b) => a + b, 0);
}

interface Cursor { t: number; k: number }

const later = (a: Cursor, b: Cursor) => a.t > b.t + EPS || (Math.abs(a.t - b.t) <= EPS && a.k > b.k) ? a : b;

export function scheduleLanes(root: SetlistNode, look: LaneLook): LaneSchedule {
  const bars: LaneBar[] = [];
  const groups: LaneGroup[] = [];
  const totalS = durationOf(root, look);

  // every cursor handed down already sits at or before its cap: a sequence
  // advances only to where its last child stopped.
  const place = (node: SetlistNode, at: Cursor, lane: number, cap: number, capOpen: boolean, groupId: string | null, leader: boolean,
    alternative = false): Cursor => {
    if (node.kind === "check") {
      const [played, other] = playedSides(node, look);
      const playedEnd = played ? Math.min(at.t + durationOf(played, look), cap) : at.t;
      const group: LaneGroup = { nodeId: node.id, type: "check", startS: at.t, endS: playedEnd, lane, lanes: laneWidth(node), startSlot: at.k, endSlot: 0 };
      groups.push(group);
      const end = played ? place(played, at, lane, cap, capOpen, node.id, false, alternative) : at;
      if (other) place(other, at, lane + (played ? laneWidth(played) : 1), playedEnd, false, node.id, false, true);
      group.endSlot = Math.abs(end.t - playedEnd) <= EPS ? end.k : 0;
      return end;
    }
    if (node.kind !== "group") {
      const natural = durationOf(node, look);
      const kind: BarKind = isRunStep(node) ? "drive" : node.kind === "command" ? "command"
        : node.kind === "wait" ? "wait" : "auto";
      const endS = Math.min(at.t + natural, cap);
      const zero = endS - at.t <= EPS;
      const slot = zero ? at.k : null;
      bars.push({
        nodeId: node.id, kind, startS: at.t, endS: zero ? at.t : endS, naturalEndS: at.t + natural,
        lane, estimated: natural === 0 && unestimated(node), leader, groupId, slot,
        openEnd: capOpen && at.t + natural > endS + EPS, ...(alternative ? { alternative: true as const } : {}),
      });
      return slot == null ? { t: endS, k: 0 } : { t: at.t, k: slot + 1 };
    }
    if (node.type === "sequence") {
      let cursor = at;
      for (const child of node.children) {
        cursor = place(child, cursor, lane, Math.min(cursor.t + durationOf(child, look), cap), capOpen, groupId, false, alternative);
      }
      return cursor;
    }
    const ownEndS = at.t + durationOf(node, look);
    const endS = Math.min(ownEndS, cap);
    const open = ownEndS < cap - EPS ? openEnded(node, look) : ownEndS > cap + EPS ? capOpen : capOpen || openEnded(node, look);
    const group: LaneGroup = { nodeId: node.id, type: node.type, startS: at.t, endS, lane, lanes: laneWidth(node), startSlot: at.k, endSlot: 0 };
    groups.push(group);
    let end: Cursor = endS - at.t <= EPS ? at : { t: endS, k: 0 };
    let offset = lane;
    node.children.forEach((child, i) => {
      const childEnd = place(child, at, offset, endS, open, node.id, node.type === "deadline" && i === 0, alternative);
      if (Math.abs(childEnd.t - endS) <= EPS) end = later(childEnd, end);
      offset += laneWidth(child);
    });
    group.endSlot = end.k;
    return { t: endS, k: end.k };
  };

  place(root, { t: 0, k: 0 }, 0, totalS, false, null, false);
  return { totalS, lanes: laneWidth(root), bars, groups, gaps: gapsOf(bars, groups) };
}

function gapsOf(bars: readonly LaneBar[], groups: readonly LaneGroup[]): LaneGap[] {
  const gaps: LaneGap[] = [];
  const widen = (atS: number, slots: number) => {
    const gap = gaps.find((candidate) => Math.abs(candidate.atS - atS) <= EPS);
    if (gap) gap.slots = Math.max(gap.slots, slots);
    else gaps.push({ atS, slots });
  };
  for (const bar of bars) if (bar.slot != null) widen(bar.startS, bar.slot + 1);
  for (const group of groups) if (group.endSlot > 0) widen(group.endS, group.endSlot);
  return gaps.sort((a, b) => a.atS - b.atS);
}

/**
 * slots left of the point at time s: every gap before s, plus `k` slots into
 * the gap at s, or all of it for "after". A bar that spans time starts after
 * the gap at its start and ends before the gap at its end.
 */
export function slotsBefore(gaps: readonly LaneGap[], s: number, k: number | "after"): number {
  let n = 0;
  for (const gap of gaps) {
    if (gap.atS < s - EPS) n += gap.slots;
    else if (Math.abs(gap.atS - s) <= EPS) n += k === "after" ? gap.slots : Math.min(k, gap.slots);
  }
  return n;
}

export const totalSlots = (gaps: readonly LaneGap[]) => gaps.reduce((n, gap) => n + gap.slots, 0);

/** time at `px` along an axis of `widthPx` whose gaps take `slotPx` per slot. A point inside a gap reads as the gap's time. */
export function timeAtPx(gaps: readonly LaneGap[], totalS: number, widthPx: number, slotPx: number, px: number): number {
  if (totalS <= 0) return 0;
  const scale = Math.max(0, widthPx - totalSlots(gaps) * slotPx) / totalS;
  let before = 0;
  for (const gap of gaps) {
    const gapStart = scale * gap.atS + before * slotPx;
    if (px < gapStart) break;
    if (px < gapStart + gap.slots * slotPx) return gap.atS;
    before += gap.slots;
  }
  if (scale <= 0) return totalS;
  return Math.max(0, Math.min(totalS, (px - before * slotPx) / scale));
}
