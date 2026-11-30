import type { Bias, RobotExtensionMode, RobotExtensionSpec } from "../paths/pathEditorStore";

export const MAX_SETLIST_TREE_DEPTH = 32;
export const MAX_SETLIST_TREE_NODES = 1024;
export const MAX_SETLIST_STRING_LENGTH = 128;
/** the most commands one run of a path carries. */
export const MAX_RUN_COMMANDS = 64;

/**
 * the plan-map key of a path drive whose own commands give its run another
 * footprint than the path's, so the preview plans that run apart from the
 * path's plan (runFootprint.ts). A step without one drives the path's plan.
 */
export function runPlanKey(nodeId: string): string {
  return `run:${nodeId}`;
}

/**
 * the plan-map key of path step `nodeId` where it runs inside the nested-auto
 * step `ownerId`, for a plan that differs between the places a nested auto
 * runs: the first route's, which starts from the drive into it there.
 */
export function placedRunKey(ownerId: string, nodeId: string): string {
  return runPlanKey(`${ownerId}/${nodeId}`);
}

/**
 * the keys `key`, a step's (`run:`) or a connecting drive's (`connect:`) plan
 * key, has at the places the nested-auto steps `owners` run it, innermost
 * first: a plan made for one place stands before the auto's own.
 */
export function placedKeys(key: string, owners: readonly string[]): string[] {
  const at = key.indexOf(":") + 1;
  return [...owners].reverse().map((owner) => `${key.slice(0, at)}${owner}/${key.slice(at)}`);
}

/** whether a plan-map key is a run's own plan (runPlanKey). */
export function isRunPlanKey(key: string): boolean {
  return key.startsWith(runPlanKey(""));
}

export type SetlistGroupType = "sequence" | "parallel" | "race" | "deadline";

/**
 * a moment a run's command starts at. Progress is measured along one leg, so
 * only a leg's commands use it; a match time counts on the auto clock; a
 * sensor starts the command once it reads true.
 */
export type RunCondition =
  | { kind: "progress"; fraction: number }
  | { kind: "matchTime"; seconds: number }
  | { kind: "sensor"; sensorId: string };

/** what a Check tests when the auto reaches it: a sensor, or the auto clock against a match time. */
export type CheckCondition = Exclude<RunCondition, { kind: "progress" }>;

/**
 * when a run's command applies. Before, during, at, after and on failure run a
 * command; end when ends the run, or its leg, early on a condition; give up
 * after ends it once it has driven that long.
 */
export type RunPhase = "before" | "during" | "at" | "after" | "endWhen" | "giveUpAfter" | "onFailure";

/**
 * one command for one run of a path in an auto. `leg` is the id of the
 * waypoint that ends the leg it covers, so the command stays on its leg while
 * the path is edited; without it the command covers the whole run.
 */
export interface RunCommand {
  id: string;
  leg?: string;
  phase: RunPhase;
  /** the command a before, during, at, after or on-failure entry runs. */
  commandId?: string;
  /** when an at entry runs its command. */
  at?: RunCondition;
  /** a during entry's window, as fractions of the path distance; absent means 0 and 1. */
  from?: number;
  to?: number;
  /** a during entry's command that runs as its window ends. */
  onEnd?: string;
  /** the Sensors entry an end-when entry checks. */
  untilSensor?: string;
  /** the code name an end-when entry checks, for a condition that is not in Sensors. */
  until?: string;
  /** how long a give-up entry lets the run, or its leg, drive, in seconds. */
  seconds?: number;
}

/**
 * a command a step runs that Library does not have: the field or method robot
 * code names it by (`spinUp`, `spinUp()`, or a C++ factory), in the language
 * it was read from. Generated code writes it as it is.
 */
export interface CodeOnlyRef {
  lang: "java" | "python" | "cpp";
  text: string;
}

/** the code a code-only step runs: a name, or a Java or Python method call with no arguments. */
export const CODE_ONLY_TEXT = /^[A-Za-z_][A-Za-z0-9_]*(?:\(\))?$/;

/**
 * the code a drive-to step's target is when only robot code has it: a name, a
 * member of one (`FieldConstants.STATION`, `field::kStation`) or a method call
 * with no arguments.
 */
export const TARGET_CODE_TEXT = /^[A-Za-z_][A-Za-z0-9_]*(?:(?:\.|::)[A-Za-z_][A-Za-z0-9_]*)*(?:\(\))?$/;

/** the id run commands name a drive-to step's one leg by, the drive to its target. */
export const TO_LEG_ID = "target";

/** the id of the path the preview drives a drive-to step along (toStep.ts), in the plan map and the paths it reads. */
export function toPathId(nodeId: string): string {
  return `to:${nodeId}`;
}

/**
 * the ids of the path of the drive-to step `nodeId` at the places the
 * nested-auto steps `owners` run it, innermost first: a nested auto's first
 * drive-to step starts where the auto that runs it has the robot, so its leg
 * differs between places (ToLeg.place).
 */
export function placedToPathIds(nodeId: string, owners: readonly string[]): string[] {
  return [...owners].reverse().map((owner) => toPathId(`${owner}/${nodeId}`));
}

export function isToPathId(id: string): boolean {
  return id.startsWith("to:");
}

export type SetlistNode =
  | {
      kind: "composer";
      id: string;
      composerId: string;
      extensionMode?: RobotExtensionMode;
      extension?: RobotExtensionSpec | null;
      /** commands for this run of the path only, whole run first, then by leg. */
      commands?: RunCommand[];
    }
  /**
   * a drive from wherever the robot is to one target, the Setlist's
   * `to(target)`: a point in meters authored for the blue alliance, with the
   * heading to arrive at in radians, or none to keep the robot's. With `code`
   * the target is a pose, a point or a supplier only robot code has, written
   * as it is, and `x` and `y` are not read. With `poseId` the target is that
   * saved waypoint: `x`, `y` and `headingRad` are the waypoint's and follow
   * it, and code names the waypoint's constant (toLinks.ts).
   */
  | {
      kind: "to";
      id: string;
      x: number;
      y: number;
      headingRad?: number;
      /** the saved waypoint the target follows. */
      poseId?: string;
      /** the curve's direction and reach at the target. */
      bias?: Bias;
      code?: CodeOnlyRef;
      /** commands for this drive, whole run first, then the drive to the target. */
      commands?: RunCommand[];
    }
  | { kind: "setlist"; id: string; setlistId: string }
  /**
   * a command from Library, or with `code` and an empty `commandId`, a command
   * only robot code has, shown as code only until Library has it.
   */
  | { kind: "command"; id: string; commandId: string; estDurationS?: number; code?: CodeOnlyRef }
  | { kind: "wait"; id: string; seconds: number }
  | { kind: "group"; id: string; type: SetlistGroupType; children: SetlistNode[] }
  /**
   * one of two sides, picked once when the auto reaches it: `yes` when the
   * condition holds, else `no`. A side is one step, or a sequence group of the
   * steps it runs in order (CheckSide). `keptSides` holds a saved side of a
   * step kind this version does not know: the side loads empty, the auto does
   * not export, and storedTree writes the side back as it was saved.
   */
  | { kind: "check"; id: string; condition: CheckCondition; yes: CheckSide | null; no: CheckSide | null;
      keptSides?: Partial<Record<CheckLane, Record<string, unknown>>> };

export type GroupNode = Extract<SetlistNode, { kind: "group" }>;
export type CommandNode = Extract<SetlistNode, { kind: "command" }>;

interface CommandWithCode { readonly id: string; readonly codeRefs: Readonly<Record<CodeOnlyRef["lang"], string>> }

/** the Library command whose code name in a code-only step's language is the step's code, if Library has one. */
export function codeCommand<T extends CommandWithCode>(node: SetlistNode, commands: Iterable<T>): T | undefined {
  if (node.kind !== "command" || !node.code) return undefined;
  const { lang, text } = node.code;
  for (const command of commands) if (command.codeRefs[lang] === text) return command;
  return undefined;
}

/** the code a step runs as code only: its code, while no Library command names it; null otherwise. */
export function codeOnlyOf(node: SetlistNode, commands: Iterable<CommandWithCode>): CodeOnlyRef | null {
  return node.kind === "command" && node.code && !codeCommand(node, commands) ? node.code : null;
}

/** the id of the Library command a command step runs: the one it names, or the one naming its code; "" for none. */
export function stepCommandId(node: CommandNode, commands: Iterable<CommandWithCode>): string {
  return node.code ? codeCommand(node, commands)?.id ?? "" : node.commandId;
}

/** a stored code-only reference, or undefined when it is missing or malformed. `form` is what its text may be. */
function readCodeOnly(value: unknown, form: RegExp = CODE_ONLY_TEXT): CodeOnlyRef | undefined {
  if (!isOwnRecord(value) || !["java", "python", "cpp"].includes(value.lang as string) || typeof value.text !== "string") return undefined;
  const text = value.text;
  return text.length <= MAX_SETLIST_STRING_LENGTH && form.test(text) && (form !== CODE_ONLY_TEXT || value.lang !== "cpp" || !text.endsWith("()"))
    ? { lang: value.lang as CodeOnlyRef["lang"], text } : undefined;
}

/** a stored bias, or undefined when it is missing or is not a finite direction and a positive finite reach. */
function readBias(value: unknown): Bias | undefined {
  if (!isOwnRecord(value)) return undefined;
  const { dirRad, reachM } = value;
  return typeof dirRad === "number" && Number.isFinite(dirRad) && typeof reachM === "number" && Number.isFinite(reachM) && reachM > 0
    ? { dirRad, reachM } : undefined;
}
export type CheckNode = Extract<SetlistNode, { kind: "check" }>;
export type ToNode = Extract<SetlistNode, { kind: "to" }>;
/** a step a Check side holds on its own: a path drive, a drive to a target, a command or another auto. */
export type LaneNode = Extract<SetlistNode, { kind: "composer" | "to" | "command" | "setlist" }>;
/**
 * what a Check side holds: one lane step, or a sequence group of the steps
 * the side runs one after another. A group side has two or more steps, or
 * one step that is not a lane step (a wait, a group or a check); a side of
 * one lane step is that step alone (sideOf). Generated code passes a group
 * side as a named Setlist of its steps.
 */
export type CheckSide = LaneNode | GroupNode;
/** a step with its own run commands: a path drive or a drive to a target. */
export type RunStep = Extract<SetlistNode, { kind: "composer" | "to" }>;

export function isRunStep(node: SetlistNode): node is RunStep {
  return node.kind === "composer" || node.kind === "to";
}

/** the path a run step drives, by its id among the paths the preview reads: its path, or a drive-to step's own (toPathId). */
export function runPathId(step: RunStep): string {
  return step.kind === "to" ? toPathId(step.id) : step.composerId;
}
export type CheckLane = "yes" | "no";

/**
 * @deprecated Stored tree using pathId, autoId, and command names. Authoring
 * uses SetlistNode and migrateSetlistTree.
 */
export type AutoNode =
  /** a drive-to step reads as a path step whose path is the step's own (toPathId). */
  | { kind: "path"; id: string; pathId: string; extensionMode?: RobotExtensionMode; extension?: RobotExtensionSpec | null; commands?: readonly RunCommand[] }
  | { kind: "auto"; id: string; autoId: string }
  | { kind: "command"; id: string; name: string; estDurationS?: number; code?: CodeOnlyRef }
  | { kind: "wait"; id: string; seconds: number }
  | { kind: "group"; id: string; type: GroupType; children: AutoNode[] }
  | { kind: "check"; id: string; yes: AutoNode | null; no: AutoNode | null };

/** @deprecated Use SetlistGroupType. */
export type GroupType = "sequential" | "parallel" | "race" | "deadline";

type LegacyGroupNode = Extract<AutoNode, { kind: "group" }>;
type TreeNode = SetlistNode | AutoNode;
type AnyGroupNode = GroupNode | LegacyGroupNode;

export interface SetlistTreeMigrationIssue {
  code: "invalid_node" | "depth_limit" | "node_limit" | "string_limit";
  path: string;
  message: string;
}

/** stored data left out as a tree loads, noted on the step `nodeId`. */
export interface SetlistTreeLoadNote {
  nodeId: string;
  /** written with the editor's names as {key} tokens (withNames), read in the current form when shown. */
  message: string;
}

export interface SetlistTreeMigrationResult {
  root: SetlistNode | null;
  issues: SetlistTreeMigrationIssue[];
  /** data the load left out; the tree loads without it. */
  notes: SetlistTreeLoadNote[];
  /**
   * the closest spot steps the load took out, wherever they sat. Tempo has no
   * closest spot step; a Check side that held one loads empty.
   */
  closestSteps: number;
  /**
   * each Until the leader finishes group whose leader was a closest spot step,
   * with the step that leads it now: its first step left, which the group now
   * ends with.
   */
  leaders: GroupLeaderChange[];
}

/** an Until the leader finishes group whose closest spot leader the load took out. */
export interface GroupLeaderChange {
  groupId: string;
  /** the group's first step after the load, its leader now. */
  leader: SetlistNode;
}

let _seq = 0;
export function nodeId(): string {
  return `node-${Date.now().toString(36)}-${(_seq++).toString(36)}`;
}

/** a copy of `node` whose every step, groups, lanes and run commands included, has a new id. */
export function withFreshIds<T extends SetlistNode>(node: T): T {
  const copy = structuredClone(node);
  const renumber = (value: SetlistNode) => {
    value.id = nodeId();
    if (isRunStep(value)) value.commands?.forEach((command) => { command.id = nodeId(); });
    innerNodes(value).forEach(renumber);
  };
  renumber(copy);
  return copy;
}

/** a Check's sides, Yes first; an empty side is left out. A group side is the group. */
export function laneSteps(node: CheckNode): LaneNode[];
export function laneSteps(node: Extract<AutoNode, { kind: "check" }>): AutoNode[];
export function laneSteps(node: CheckNode | Extract<AutoNode, { kind: "check" }>): TreeNode[] {
  return [node.yes, node.no].filter((lane): lane is NonNullable<typeof lane> => lane != null);
}

/** the steps directly inside a node: a group's children, or a Check's lane steps. */
export function innerNodes(node: SetlistNode): SetlistNode[];
export function innerNodes(node: AutoNode): AutoNode[];
export function innerNodes(node: TreeNode): TreeNode[];
export function innerNodes(node: TreeNode): TreeNode[] {
  if (node.kind === "group") return node.children;
  if (node.kind === "check") return laneSteps(node as CheckNode);
  return [];
}

/** the side of `check` that holds the step `id` itself or as one of its group's steps, or null. */
export function laneOf(check: CheckNode, id: string): CheckLane | null {
  const holds = (side: CheckSide | null) => side != null && (side.id === id || sideSteps(side).some((step) => step.id === id));
  return holds(check.yes) ? "yes" : holds(check.no) ? "no" : null;
}

/** whether `node` can be a Check side on its own (LaneNode). */
export function isLaneNode(node: SetlistNode): node is LaneNode {
  return node.kind === "composer" || node.kind === "to" || node.kind === "command" || node.kind === "setlist";
}

/** the steps a Check side runs, in order: a group side's steps, or the one step. */
export function sideSteps(side: CheckSide | null): SetlistNode[] {
  if (side == null) return [];
  return side.kind === "group" ? side.children : [side];
}

/**
 * the side that runs `steps` in order: none for no steps, the step itself for
 * one lane step, else a sequence group of them, keeping `groupId` when given.
 */
export function sideOf(steps: readonly SetlistNode[], groupId?: string): CheckSide | null {
  if (steps.length === 0) return null;
  if (steps.length === 1 && isLaneNode(steps[0])) return steps[0];
  return { kind: "group", id: groupId ?? nodeId(), type: "sequence", children: [...steps] };
}

/** the Check whose side holds the step `stepId`, as the side or one of its group's steps, and which side. */
export function checkSideOf(root: SetlistNode, stepId: string): { check: CheckNode; lane: CheckLane } | null {
  if (root.kind === "check") {
    const lane = laneOf(root, stepId);
    if (lane) return { check: root, lane };
  }
  for (const child of innerNodes(root)) {
    const found = checkSideOf(child, stepId);
    if (found) return found;
  }
  return null;
}

export function emptySetlistGroup(type: SetlistGroupType = "sequence"): SetlistNode {
  return { kind: "group", id: nodeId(), type, children: [] };
}

/** @deprecated Legacy Auto Builder factory; use emptySetlistGroup. */
export function emptyGroup(type: GroupType = "sequential"): AutoNode {
  return { kind: "group", id: nodeId(), type, children: [] };
}

/**
 * @deprecated Read-only bridge for legacy preview/export consumers. Persisted and edited data is
 * SetlistNode.
 */
export function toLegacyAutoNode(node: SetlistNode | AutoNode): AutoNode {
  switch (node.kind) {
    case "path":
    case "auto":
      return node;
    case "composer":
      return {
        kind: "path", id: node.id, pathId: node.composerId,
        extensionMode: node.extensionMode, extension: node.extension,
        ...(node.commands ? { commands: node.commands } : {}),
      };
    case "to":
      return { kind: "path", id: node.id, pathId: toPathId(node.id), ...(node.commands ? { commands: node.commands } : {}) };
    case "setlist":
      return { kind: "auto", id: node.id, autoId: node.setlistId };
    case "command":
      return "commandId" in node
        ? { kind: "command", id: node.id, name: node.commandId, estDurationS: node.estDurationS, ...(node.code ? { code: node.code } : {}) }
        : node;
    case "wait":
      return node;
    case "group":
      return {
        kind: "group",
        id: node.id,
        type: node.type === "sequence" ? "sequential" : node.type,
        children: node.children.map(toLegacyAutoNode),
      };
    case "check":
      return {
        kind: "check", id: node.id,
        yes: node.yes == null ? null : toLegacyAutoNode(node.yes),
        no: node.no == null ? null : toLegacyAutoNode(node.no),
      };
  }
}

export function isGroup(node: SetlistNode): node is GroupNode;
export function isGroup(node: AutoNode): node is LegacyGroupNode;
export function isGroup(node: TreeNode): node is AnyGroupNode;
export function isGroup(node: TreeNode): node is AnyGroupNode {
  return node.kind === "group";
}

export function isDriveLeaf(node: TreeNode): boolean {
  return node.kind === "composer" || node.kind === "to" || node.kind === "setlist" || node.kind === "path" || node.kind === "auto";
}

export function findNode<T extends TreeNode>(root: T, id: string): T | null {
  if (root.id === id) return root;
  for (const child of innerNodes(root)) {
    const found = findNode(child, id);
    if (found) return found as T;
  }
  return null;
}

/** the group or Check that holds `id` directly. */
export function findParent<T extends TreeNode>(root: T, id: string): T | null {
  for (const child of innerNodes(root)) {
    if (child.id === id) return root;
    const found = findParent(child, id);
    if (found) return found as T;
  }
  return null;
}

export function countNodes(root: TreeNode): number {
  return 1 + innerNodes(root).reduce((count, child) => count + countNodes(child), 0);
}

/** immutable rebuild applying `fn` to the group whose id matches, a group side of a Check included. */
function mapGroup<T extends TreeNode>(root: T, id: string, fn: (group: AnyGroupNode) => TreeNode[]): T {
  if (root.kind === "check") {
    const check = root as Extract<TreeNode, { kind: "check" }>;
    const side = (step: TreeNode | null) => step == null ? null : mapGroup(step, id, fn);
    const yes = side(check.yes), no = side(check.no);
    return yes === check.yes && no === check.no ? root : { ...check, yes, no } as T;
  }
  if (!isGroup(root)) return root;
  const children = root.id === id ? fn(root) : root.children.map((child) => mapGroup(child, id, fn));
  return { ...root, children } as T;
}

export function addChild<T extends TreeNode>(root: T, parentId: string, node: T): T {
  return mapGroup(root, parentId, (group) => [...group.children, node]);
}

/** `root` without the step `id`; a Check lane that held it is left empty. */
export function removeNode<T extends TreeNode>(root: T, id: string): T {
  if (root.kind === "check") {
    const check = root as Extract<TreeNode, { kind: "check" }>;
    const lane = (step: TreeNode | null) => step == null || step.id === id ? null : removeNode(step, id);
    return { ...check, yes: lane(check.yes), no: lane(check.no) } as T;
  }
  if (!isGroup(root)) return root;
  return {
    ...root,
    children: root.children.filter((child) => child.id !== id).map((child) => removeNode(child, id)),
  } as T;
}

export function updateNode<T extends TreeNode>(root: T, id: string, patch: Partial<T>): T {
  if (root.id === id) {
    if ("kind" in patch && patch.kind !== undefined && patch.kind !== root.kind) return root;
    return { ...root, ...patch } as T;
  }
  if (root.kind === "check") {
    const check = root as Extract<TreeNode, { kind: "check" }>;
    const lane = (step: TreeNode | null) => step == null ? null : updateNode(step, id, patch as Partial<typeof step>);
    return { ...check, yes: lane(check.yes), no: lane(check.no) } as T;
  }
  return isGroup(root)
    ? { ...root, children: root.children.map((child) => updateNode(child, id, patch as Partial<typeof child>)) } as T
    : root;
}

/** `root` with lane `lane` of the Check `checkId` holding `step`, or empty for null. */
export function setLane(root: SetlistNode, checkId: string, lane: CheckLane, step: CheckSide | null): SetlistNode {
  if (root.id === checkId && root.kind === "check") {
    // a new step, or none, takes the place of a side kept from a newer version.
    const { keptSides, ...check } = root;
    const { [lane]: _replaced, ...otherSides } = keptSides ?? {};
    return { ...check, [lane]: step, ...(Object.keys(otherSides).length > 0 ? { keptSides: otherSides } : {}) };
  }
  if (root.kind === "check") {
    const side = (value: CheckSide | null) => value == null ? null : setLane(value, checkId, lane, step) as CheckSide;
    return { ...root, yes: side(root.yes), no: side(root.no) };
  }
  return root.kind === "group" ? { ...root, children: root.children.map((child) => setLane(child, checkId, lane, step)) } : root;
}

export function moveNode<T extends TreeNode>(root: T, id: string, direction: -1 | 1): T {
  const parent = findParent(root, id);
  if (!parent || !isGroup(parent)) return root;
  return mapGroup(root, parent.id, (group) => {
    const index = group.children.findIndex((child) => child.id === id);
    const target = index + direction;
    if (index < 0 || target < 0 || target >= group.children.length) return group.children;
    const children = group.children.slice();
    [children[index], children[target]] = [children[target], children[index]];
    return children;
  });
}

export function moveNodeBefore<T extends TreeNode>(root: T, id: string, targetId: string): T {
  return moveNodeRelative(root, id, targetId, "before");
}

export function moveNodeAfter<T extends TreeNode>(root: T, id: string, targetId: string): T {
  return moveNodeRelative(root, id, targetId, "after");
}

function moveNodeRelative<T extends TreeNode>(
  root: T,
  id: string,
  targetId: string,
  position: "before" | "after",
): T {
  if (id === targetId) return root;
  const node = findNode(root, id);
  const targetParent = findParent(root, targetId);
  if (!node || !targetParent || !isGroup(targetParent)) return root;
  if (isGroup(node) && findNode(node, targetId)) return root;
  const without = removeNode(root, id);
  return mapGroup(without, targetParent.id, (group) => {
    const targetIndex = group.children.findIndex((child) => child.id === targetId);
    if (targetIndex < 0) return group.children;
    const children: TreeNode[] = [...group.children];
    children.splice(targetIndex + (position === "after" ? 1 : 0), 0, node);
    return children;
  });
}

export function wrapInGroup<T extends TreeNode>(
  root: T,
  id: string,
  type: T extends SetlistNode ? SetlistGroupType : GroupType,
): T {
  const node = findNode(root, id);
  if (!node) return root;
  const wrapped = { kind: "group", id: nodeId(), type, children: [node] } as unknown as T;
  const parent = findParent(root, id);
  if (!parent) return wrapped;
  return mapGroup(root, parent.id, (group) =>
    group.children.map((child) => (child.id === id ? wrapped : child)));
}

export function indentNode<T extends TreeNode>(root: T, id: string): T {
  const parent = findParent(root, id);
  if (!parent || !isGroup(parent)) return root;
  const index = parent.children.findIndex((child) => child.id === id);
  const previous = parent.children[index - 1];
  if (!previous || !isGroup(previous)) return root;
  const node = parent.children[index];
  const without = removeNode(root, id);
  return mapGroup(without, previous.id, (group) => [...group.children, node]);
}

export function outdentNode<T extends TreeNode>(root: T, id: string): T {
  const parent = findParent(root, id);
  if (!parent) return root;
  const grandparent = findParent(root, parent.id);
  if (!grandparent || !isGroup(grandparent)) return root;
  const node = findNode(root, id);
  if (!node) return root;
  return mapGroup(removeNode(root, id), grandparent.id, (group) => {
    const parentIndex = group.children.findIndex((child) => child.id === parent.id);
    const children: TreeNode[] = [...group.children];
    children.splice(parentIndex + 1, 0, node);
    return children;
  });
}

/**
 * parse both legacy Auto Builder trees and the current typed Setlist tree. A bounded iterative
 * preflight prevents hostile imported nesting from reaching the recursive typed reconstruction.
 * stable reference IDs are not resolved here: dangling references survive so the validator and
 * UI can link diagnostics to their original node. A stored `conductor` step names a definition
 * the editor cannot open, so it loads as a command step whose ID resolves to no command: it
 * keeps its place, shows as a missing command, and blocks export until it is replaced or deleted.
 * A stored `closest` step is a kind Tempo does not have: it is taken out and counted in
 * `closestSteps`, and a tree that is one loads with no root. An Until the leader finishes
 * group it led is listed in `leaders` with the step that leads it now.
 */
export function migrateSetlistTree(raw: unknown): SetlistTreeMigrationResult {
  const issue = preflightTree(raw);
  if (issue) return { root: null, issues: [issue], notes: [], closestSteps: 0, leaders: [] };
  const load: TreeLoad = { notes: [], closestSteps: 0, leaders: [] };
  return { root: migrateNode(raw as Record<string, unknown>, load), issues: [], ...load };
}

/** what a tree's load collects besides its steps. */
interface TreeLoad {
  notes: SetlistTreeLoadNote[];
  closestSteps: number;
  leaders: GroupLeaderChange[];
}

function preflightTree(raw: unknown): SetlistTreeMigrationIssue | null {
  const stack: Array<{ value: unknown; depth: number; path: string; lane?: boolean }> =
    [{ value: raw, depth: 0, path: "$" }];
  let nodes = 0;
  while (stack.length > 0) {
    const current = stack.pop()!;
    if (current.depth > MAX_SETLIST_TREE_DEPTH) {
      return {
        code: "depth_limit", path: current.path,
        message: `This auto's steps are nested more than ${MAX_SETLIST_TREE_DEPTH} levels deep, which Tempo can't load. Flatten the groups in the file, or re-create the auto.`,
      };
    }
    nodes++;
    if (nodes > MAX_SETLIST_TREE_NODES) {
      return {
        code: "node_limit", path: current.path,
        message: `This auto has more than ${MAX_SETLIST_TREE_NODES} steps and groups, which Tempo can't load. Split it into smaller autos.`,
      };
    }
    // migrateNode leaves out a Check side that cannot be read, with a note, and keeps one of an unknown kind.
    if (current.lane && laneState(current.value) !== "step") continue;
    if (!isOwnRecord(current.value)) return invalidNode(current.path);
    const value = current.value;
    if (!ownString(value, "kind") || !ownString(value, "id")) return invalidNode(current.path);
    for (const key of ["kind", "id"] as const) {
      if ((value[key] as string).length > MAX_SETLIST_STRING_LENGTH) {
        return stringLimit(`${current.path}.${key}`);
      }
    }
    const kind = value.kind;
    if (kind === "group") {
      if (!Object.hasOwn(value, "type") || !Object.hasOwn(value, "children")
          || !Array.isArray(value.children)) return invalidNode(current.path);
      if (value.type !== "sequence" && value.type !== "sequential" && value.type !== "parallel"
          && value.type !== "race" && value.type !== "deadline") return invalidNode(current.path);
      for (let i = value.children.length - 1; i >= 0; i--) {
        stack.push({ value: value.children[i], depth: current.depth + 1, path: `${current.path}.children[${i}]` });
      }
      continue;
    }
    if (kind === "check") {
      for (const lane of ["no", "yes"] as const) {
        if (!Object.hasOwn(value, lane) || value[lane] === null) continue;
        stack.push({ value: value[lane], depth: current.depth + 1, path: `${current.path}.${lane}`, lane: true });
      }
      continue;
    }
    const issue = leafIssue(value, current.path);
    if (issue) return issue;
  }
  return null;
}

/** the issue with a stored step that is neither a group nor a check, or null when it loads. */
function leafIssue(value: Record<string, unknown>, path: string): SetlistTreeMigrationIssue | null {
  const kind = value.kind;
  const refKey = kind === "path" ? "pathId"
    : kind === "auto" ? "autoId"
    : kind === "composer" ? "composerId"
    : kind === "conductor" ? "conductorId"
    : kind === "setlist" ? "setlistId"
    : kind === "command" ? (Object.hasOwn(value, "commandId") ? "commandId" : "name")
    : null;
  if (refKey !== null) {
    if (!ownString(value, refKey)) return invalidNode(path);
    if ((value[refKey] as string).length > MAX_SETLIST_STRING_LENGTH) return stringLimit(`${path}.${refKey}`);
    return null;
  }
  if (kind === "wait") {
    return typeof value.seconds === "number" && Number.isFinite(value.seconds) && value.seconds >= 0 ? null : invalidNode(path);
  }
  if (kind === "to") {
    const finite = (key: string) => typeof value[key] === "number" && Number.isFinite(value[key]);
    return finite("x") && finite("y") && (!Object.hasOwn(value, "headingRad") || finite("headingRad")) ? null : invalidNode(path);
  }
  // a closest spot step loads as nothing, whatever it holds (migrateNode).
  if (kind === "closest") return null;
  return invalidNode(path);
}

/** a stored step as it loads, or null for a closest spot step, which the load takes out. */
function migrateNode(value: Record<string, unknown>, load: TreeLoad): SetlistNode | null {
  const { notes } = load;
  const id = value.id as string;
  switch (value.kind) {
    case "path":
    case "composer": {
      const result: Extract<SetlistNode, { kind: "composer" }> = {
        kind: "composer", id,
        composerId: (value.kind === "path" ? value.pathId : value.composerId) as string,
      };
      if (Object.hasOwn(value, "extensionMode")) {
        result.extensionMode = value.extensionMode as RobotExtensionMode;
      }
      if (Object.hasOwn(value, "extension")) {
        result.extension = value.extension as RobotExtensionSpec | null;
      }
      if (Object.hasOwn(value, "commands")) {
        const commands = readRunCommands(value.commands, id, notes);
        if (commands) result.commands = commands;
      }
      return result;
    }
    case "to": {
      const result: ToNode = { kind: "to", id, x: value.x as number, y: value.y as number };
      if (Object.hasOwn(value, "headingRad")) result.headingRad = value.headingRad as number;
      // a link needs the heading its waypoint gives; a target in code has no waypoint.
      if (typeof value.poseId === "string" && value.poseId && result.headingRad != null && !Object.hasOwn(value, "code")) result.poseId = value.poseId;
      const bias = readBias(value.bias);
      if (bias) result.bias = bias;
      else if (Object.hasOwn(value, "bias")) notes.push({ nodeId: id, message: "This drive's bias could not be read and was left out." });
      const code = readCodeOnly(value.code, TARGET_CODE_TEXT);
      if (code) result.code = code;
      else if (Object.hasOwn(value, "code")) notes.push({ nodeId: id, message: "This drive's target in code could not be read. It drives to the point saved with it." });
      if (Object.hasOwn(value, "commands")) {
        const commands = readRunCommands(value.commands, id, notes);
        if (commands) result.commands = commands;
      }
      return result;
    }
    case "closest":
      load.closestSteps++;
      return null;
    case "check": {
      const kept: Partial<Record<CheckLane, Record<string, unknown>>> = {};
      const lane = (key: CheckLane): CheckSide | null => {
        if (!Object.hasOwn(value, key) || value[key] === null) return null;
        const step = value[key];
        const state = laneState(step);
        if (state === "step") {
          const side = migrateNode(step as Record<string, unknown>, load);
          return side?.kind === "group" ? sideOf(side.children, side.id) : side as CheckSide | null;
        }
        if (state === "unknown") {
          kept[key] = structuredClone(step as Record<string, unknown>);
          return null;
        }
        notes.push({ nodeId: id, message: `The {${key === "yes" ? "check.yes" : "check.no"}} side of this check could not be read, and it was left out.` });
        return null;
      };
      let condition = readCondition(value.condition);
      if (condition?.kind === "progress" || condition == null) {
        notes.push({ nodeId: id, message: "What this check tests could not be read. Pick a sensor or a match time." });
        condition = { kind: "sensor", sensorId: "" };
      }
      const check: CheckNode = { kind: "check", id, condition: condition as CheckCondition, yes: lane("yes"), no: lane("no") };
      // an edited tree is migrated again, and its empty sides keep what they kept.
      const carried = isOwnRecord(value.keptSides) ? value.keptSides : {};
      for (const key of ["yes", "no"] as const) {
        if (check[key] == null && kept[key] == null && laneState(carried[key]) === "unknown") {
          kept[key] = structuredClone(carried[key] as Record<string, unknown>);
        }
      }
      return Object.keys(kept).length > 0 ? { ...check, keptSides: kept } : check;
    }
    case "conductor":
      return { kind: "command", id, commandId: value.conductorId as string };
    case "auto":
    case "setlist":
      return {
        kind: "setlist", id,
        setlistId: (value.kind === "auto" ? value.autoId : value.setlistId) as string,
      };
    case "command": {
      const result: Extract<SetlistNode, { kind: "command" }> = {
        kind: "command", id,
        commandId: (Object.hasOwn(value, "commandId") ? value.commandId : value.name) as string,
      };
      if (typeof value.estDurationS === "number" && Number.isFinite(value.estDurationS)) {
        result.estDurationS = value.estDurationS;
      }
      const code = result.commandId === "" ? readCodeOnly(value.code) : undefined;
      if (code) result.code = code;
      return result;
    }
    case "wait":
      return { kind: "wait", id, seconds: value.seconds as number };
    case "group": {
      const stored = value.children as Record<string, unknown>[];
      const children = stored.flatMap((child) => migrateNode(child, load) ?? []);
      // the first step of an Until the leader finishes group leads it; one
      // that was a closest spot step leaves the step after it leading.
      if (value.type === "deadline" && stored[0]?.kind === "closest" && children.length > 0) {
        load.leaders.push({ groupId: id, leader: children[0] });
      }
      return {
        kind: "group", id,
        type: value.type === "sequential" ? "sequence" : value.type as SetlistGroupType,
        children,
      };
    }
    default:
      throw new Error("unreachable after Setlist tree preflight");
  }
}

/**
 * the stored kinds a Check lane may hold; a `conductor` loads as a missing
 * command, and a `closest` step as an empty side.
 */
const LANE_KINDS: ReadonlySet<string> = new Set(["composer", "path", "to", "closest", "command", "conductor", "setlist", "auto"]);

/** every stored step kind this version reads, current and legacy. */
const KNOWN_KINDS: ReadonlySet<string> = new Set([...LANE_KINDS, "group", "wait", "check"]);

/**
 * what a stored Check side is: a step a side holds (a path drive, a command or
 * an auto), or a sequence group of the side's steps, that loads; a step of a
 * kind this version does not know, as a newer version may write, kept as
 * saved; or one that cannot be read.
 */
function laneState(value: unknown): "step" | "unknown" | "unreadable" {
  if (!isOwnRecord(value) || !ownString(value, "id") || !ownString(value, "kind")) return "unreadable";
  if ((value.id as string).length > MAX_SETLIST_STRING_LENGTH || (value.kind as string).length > MAX_SETLIST_STRING_LENGTH) return "unreadable";
  if (!KNOWN_KINDS.has(value.kind as string)) return "unknown";
  if (value.kind === "group") {
    return (value.type === "sequence" || value.type === "sequential") && Array.isArray(value.children) && value.children.length > 0 ? "step" : "unreadable";
  }
  return LANE_KINDS.has(value.kind as string) && leafIssue(value, "$") == null ? "step" : "unreadable";
}

/**
 * the tree as it is stored: each Check side kept from a newer version back in
 * its place, so saving an auto writes what was loaded.
 */
export function storedTree(node: SetlistNode): SetlistNode {
  if (node.kind === "group") return { ...node, children: node.children.map(storedTree) };
  if (node.kind !== "check") return node;
  const side = (value: CheckSide | null) => value == null ? null : storedTree(value) as CheckSide;
  const { keptSides, ...check } = node;
  const yes = side(check.yes), no = side(check.no);
  if (!keptSides) return { ...node, yes, no };
  return { ...check, yes: yes ?? keptSides.yes as unknown as CheckSide ?? null, no: no ?? keptSides.no as unknown as CheckSide ?? null };
}

/** the run command phases and condition kinds this version reads and writes. */
export const RUN_PHASES: ReadonlySet<string> = new Set<RunPhase>(["before", "during", "at", "after", "endWhen", "giveUpAfter", "onFailure"]);
export const CONDITION_KINDS: ReadonlySet<string> = new Set<RunCondition["kind"]>(["progress", "matchTime", "sensor"]);

/** whether a stored run command is one this version writes: a known phase, and a known condition if it has one. */
export function isKnownRunCommand(entry: RunCommand): boolean {
  return RUN_PHASES.has(entry.phase) && (entry.at == null || CONDITION_KINDS.has(entry.at.kind));
}

/**
 * a stored condition as it loads: a known kind with the fields it needs; an
 * unknown kind, as a newer version may write, kept as it is; or null for one
 * that cannot be read.
 */
function readCondition(raw: unknown): RunCondition | null {
  if (!isOwnRecord(raw) || !ownString(raw, "kind")) return null;
  const finite = (key: string) => typeof raw[key] === "number" && Number.isFinite(raw[key]);
  switch (raw.kind) {
    case "progress": return finite("fraction") ? { kind: "progress", fraction: raw.fraction as number } : null;
    case "matchTime": return finite("seconds") ? { kind: "matchTime", seconds: raw.seconds as number } : null;
    case "sensor":
      return ownString(raw, "sensorId") && (raw.sensorId as string).length <= MAX_SETLIST_STRING_LENGTH
        ? { kind: "sensor", sensorId: raw.sensorId as string } : null;
    default: return structuredClone(raw) as unknown as RunCondition;
  }
}

/**
 * a stored run command as it loads, with the fields it has and no others, or
 * null when it cannot be read. One of a phase this version does not know,
 * as a newer version may write, is kept as it is.
 */
function readRunCommand(raw: unknown): RunCommand | null {
  if (!isOwnRecord(raw) || !ownString(raw, "id") || !ownString(raw, "phase")) return null;
  if ((raw.id as string).length > MAX_SETLIST_STRING_LENGTH) return null;
  if (!RUN_PHASES.has(raw.phase as string)) return structuredClone(raw) as unknown as RunCommand;
  const result: RunCommand = { id: raw.id as string, phase: raw.phase as RunPhase };
  for (const key of ["leg", "commandId", "onEnd", "untilSensor", "until"] as const) {
    if (!Object.hasOwn(raw, key)) continue;
    if (typeof raw[key] !== "string" || (raw[key] as string).length > MAX_SETLIST_STRING_LENGTH) return null;
    result[key] = raw[key] as string;
  }
  if (Object.hasOwn(raw, "at")) {
    const at = readCondition(raw.at);
    if (!at) return null;
    result.at = at;
  }
  for (const key of ["from", "to"] as const) {
    if (Object.hasOwn(raw, key)) {
      if (typeof raw[key] !== "number" || !Number.isFinite(raw[key])) return null;
      result[key] = raw[key];
    }
  }
  if (Object.hasOwn(raw, "seconds")) {
    if (typeof raw.seconds !== "number" || !Number.isFinite(raw.seconds)) return null;
    result.seconds = raw.seconds;
  }
  return result;
}

/**
 * a run's stored commands as they load: the first MAX_RUN_COMMANDS, without
 * any that cannot be read, each left out with a note on the drive step.
 */
function readRunCommands(raw: unknown, stepId: string, notes: SetlistTreeLoadNote[]): RunCommand[] | undefined {
  if (!Array.isArray(raw)) {
    notes.push({ nodeId: stepId, message: "This drive's own commands could not be read and were left out." });
    return undefined;
  }
  if (raw.length > MAX_RUN_COMMANDS) {
    notes.push({ nodeId: stepId, message: `This drive had ${raw.length} commands of its own; the first ${MAX_RUN_COMMANDS} are kept.` });
  }
  const read = raw.slice(0, MAX_RUN_COMMANDS).map(readRunCommand);
  const kept = read.filter((entry): entry is RunCommand => entry != null);
  const dropped = read.length - kept.length;
  if (dropped > 0) {
    notes.push({ nodeId: stepId, message: `${dropped === 1 ? "One" : dropped} of this drive's own commands could not be read and ${dropped === 1 ? "was" : "were"} left out.` });
  }
  return kept.length > 0 ? kept : undefined;
}

function isOwnRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function ownString(value: Record<string, unknown>, key: string): boolean {
  return Object.hasOwn(value, key) && typeof value[key] === "string";
}

function invalidNode(path: string): SetlistTreeMigrationIssue {
  return { code: "invalid_node", path, message: "This auto's file has a step Tempo doesn't recognize, so it can't be loaded. Re-export the auto from Tempo, or fix the file." };
}

function stringLimit(path: string): SetlistTreeMigrationIssue {
  return {
    code: "string_limit", path,
    message: `A name or ID in this auto's file is longer than ${MAX_SETLIST_STRING_LENGTH} characters, so it can't be loaded. Shorten it in the file.`,
  };
}
