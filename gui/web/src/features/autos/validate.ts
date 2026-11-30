import { joinQuantityText, type QuantityText } from "../../units/measurements";
import { languageLabel, type CommandCodeLanguage, type NamedCommandLookup } from "../bindings/commandLookup";
import { NO_SENSORS, type SensorLookup } from "../bindings/sensorLookup";
import { drivenPathChecks } from "../paths/pathChecks";
import { buildCommandCallMap } from "../bindings/extensionResolve";
import type { PathProject } from "../../workspace/projectStore";
import { isLinearAuto, referenceCycle, type AutoLookup } from "./linearize";
import {
  summarizeSetlistRoute,
  type ComposerRouteDefinition,
  type SetlistRouteLookup,
} from "./routeSummary";
import { innerNodes, isDriveLeaf, isGroup, stepCommandId, type AutoNode, type SetlistNode } from "./tree";
import { groupLabel } from "./labels";
import { checkIssues, runCommandIssues } from "./runChecks";
import { EDITOR_FRAME_IDENTITY } from "./pathRoute";
import { toRunPath } from "./toStep";
import { offFieldAxis, offFieldReason, routeFieldBounds } from "../paths/fieldBounds";
import { quantityText } from "../../units/measurements";

export interface ValidateCtx extends SetlistRouteLookup {
  hostSetlistId: string;
  composerRoute(id: string): ComposerRouteDefinition | undefined;
  setlistRoot(id: string): SetlistNode | undefined;
  namedCommands: NamedCommandLookup;
  language: CommandCodeLanguage;
  /** a nested auto's name, written in front of the issues found inside it. */
  setlistName?(id: string): string | undefined;
  /** the path a drive step runs, for the checks its own code makes: crossing depths,
   *  limits, and the sensors its legs end on. Without it those checks are left to export. */
  composerPath?(id: string): PathProject | undefined;
  /** the sensors a path's End when names; none when omitted. */
  sensors?: SensorLookup;
}

/** @deprecated Validation context for stored AutoNode trees with path and auto references. */
export interface LegacyValidateCtx {
  pathExists(id: string): boolean;
  autoRoot(id: string): AutoNode | undefined;
  hostAutoId: string;
}

export interface AutoError {
  nodeId: string;
  code: string;
  message: QuantityText;
  language?: CommandCodeLanguage;
  path?: string;
  /** on a driven path's own check: the same key export gives it, so a view lists it once. */
  key?: string;
  /** the id of the drive step's own command the issue is about; the Commands list shows it on that entry. */
  runCommand?: string;
  /** a note that does not stop export: saved data the load left out. */
  notice?: boolean;
  /**
   * on an issue moved from inside a nested auto onto the step that runs it:
   * each nested auto and node it stands for. Issues from several nodes with
   * the same message share one entry per step.
   */
  sources?: readonly IssueSource[];
}

export interface IssueSource {
  setlistId: string;
  nodeId: string;
}

/**
 * a step's issues as the lines its settings and its issue mark show: one per
 * message, with how many times it occurs when two commands share one, each
 * keyed by its path.
 */
export function issueLines(issues: readonly AutoError[]): { key: string; text: QuantityText }[] {
  const lines = new Map<string, { key: string; message: QuantityText; count: number }>();
  for (const issue of issues) {
    const identity = JSON.stringify(issue.message);
    const line = lines.get(identity);
    if (line) line.count++;
    else lines.set(identity, { key: `${issue.path ?? ""}\u0000${issue.code}\u0000${identity}`, message: issue.message, count: 1 });
  }
  return [...lines.values()].map(({ message, key, count }) => ({ key, text: count > 1 ? joinQuantityText([message, ` (${count} times)`], "") : message }));
}

/**
 * the number of distinct problems in a validation result. An issue moved onto
 * several steps counts once, and an entry that stands for several nested
 * nodes counts once per node. A driven path's checks on one step count once
 * per key, since one step can carry several of the same kind, and a run's
 * commands count once per path: two commands without a pick are two problems,
 * two that share one command's missing code name are one.
 */
export function countIssues(issues: readonly AutoError[]): number {
  const found = new Set<string>();
  for (const issue of issues) {
    const kind = `${issue.code}\u0000${issue.language ?? ""}\u0000${issue.key ?? ""}\u0000${issue.path ?? ""}`;
    if (!issue.sources) found.add(`\u0000${issue.nodeId}\u0000${kind}`);
    else for (const source of issue.sources) found.add(`${source.setlistId}\u0000${source.nodeId}\u0000${kind}`);
  }
  return found.size;
}

/** validate one typed Setlist definition without executing callbacks or resolving names at runtime. */
export function validateAuto(root: SetlistNode, ctx: ValidateCtx): AutoError[];
/** @deprecated Use a typed SetlistNode and ValidateCtx. */
export function validateAuto(root: AutoNode, ctx: LegacyValidateCtx): AutoError[];
export function validateAuto(
  root: SetlistNode | AutoNode,
  ctx: ValidateCtx | LegacyValidateCtx,
): AutoError[] {
  if (isLegacyValidateCtx(ctx)) {
    // the overload keeps this legacy root/context pair correlated at every call site.
    return validateLegacyAuto(root as AutoNode, ctx);
  }
  return validateSetlistAuto(root as SetlistNode, ctx);
}

function isLegacyValidateCtx(ctx: ValidateCtx | LegacyValidateCtx): ctx is LegacyValidateCtx {
  return "pathExists" in ctx;
}

/**
 * an issue as found, before it moves: `setlistId` names the nested auto whose
 * own tree holds `nodeId`, and is absent for a node of the validated auto.
 * Node ids repeat across autos (every migrated legacy auto has the root
 * `legacy-root`), so the id alone cannot say which auto holds it.
 */
interface FoundIssue extends AutoError {
  setlistId?: string;
}

function validateSetlistAuto(root: SetlistNode, ctx: ValidateCtx): AutoError[] {
  const errors: FoundIssue[] = [...summarizeSetlistRoute(root, ctx).issues, ...frameIssues(root, ctx)];
  if (runsNothing(root)) errors.push(emptyAuto(root));
  const visitedDefinitions = new Set<string>();
  const activeDefinitions = new Set<string>([ctx.hostSetlistId]);
  validateNode(root, ctx, errors, visitedDefinitions, activeDefinitions, undefined);
  return onListedSteps(root, dedupeErrors(errors), ctx);
}

/**
 * the step list holds only the validated auto's own nodes. An issue found
 * inside a nested auto moves to every step here that runs that auto, directly
 * or through further nested autos, and names the auto that holds the node.
 */
function onListedSteps(root: SetlistNode, errors: readonly FoundIssue[], ctx: ValidateCtx): AutoError[] {
  const runners: Array<Extract<SetlistNode, { kind: "setlist" }>> = [];
  forEachNode(root, (node) => { if (node.kind === "setlist") runners.push(node); });

  // nested auto -> the autos its own tree runs.
  const runs = new Map<string, string[]>();
  const reachedFrom = (setlistId: string): Set<string> => {
    const reached = new Set<string>();
    const pending = [setlistId];
    while (pending.length > 0) {
      const id = pending.pop()!;
      if (reached.has(id) || id === ctx.hostSetlistId) continue;
      reached.add(id);
      let inner = runs.get(id);
      if (!inner) {
        const found: string[] = [];
        const nested = ctx.setlistRoot(id);
        if (nested) forEachNode(nested, (node) => { if (node.kind === "setlist") found.push(node.setlistId); });
        runs.set(id, inner = found);
      }
      pending.push(...inner);
    }
    return reached;
  };
  const reach = runners.map((step) => ({ step, autos: reachedFrom(step.setlistId) }));

  // one entry per step and message; a moved entry keeps every node it stands for.
  const placed = new Map<string, { error: AutoError; sources: IssueSource[] }>();
  const add = (error: AutoError, source?: IssueSource): void => {
    const key = `${source ? "moved" : "own"}\u0000${error.nodeId}\u0000${error.code}\u0000${error.language ?? ""}\u0000${JSON.stringify(error.message)}\u0000${error.runCommand ?? ""}`;
    const entry = placed.get(key);
    if (!entry) placed.set(key, { error, sources: source ? [source] : [] });
    else if (source && !entry.sources.some((known) => known.setlistId === source.setlistId && known.nodeId === source.nodeId)) {
      entry.sources.push(source);
    }
  };
  for (const { setlistId: inside, ...error } of errors) {
    const owners = inside === undefined ? [] : reach.filter(({ autos }) => autos.has(inside));
    if (inside === undefined || owners.length === 0) { add(error); continue; }
    const name = ctx.setlistName?.(inside);
    const message = name ? joinQuantityText([name, error.message], ": ") : error.message;
    // a command of a drive inside the nested auto is not one of this auto's.
    const { runCommand: _inner, ...moved } = error;
    for (const { step } of owners) add({ ...moved, nodeId: step.id, message }, { setlistId: inside, nodeId: error.nodeId });
  }
  return [...placed.values()].map(({ error, sources }) => sources.length > 0 ? { ...error, sources } : error);
}

/**
 * true when a Setlist built from this node would hold no steps: it is a
 * "One after another" group holding nothing, or only such groups, since export
 * writes the steps of such a group straight into the Setlist that holds it.
 * The Java, Python and C++ bindings all refuse to freeze a Setlist with no steps.
 */
function runsNothing(node: SetlistNode): boolean {
  return node.kind === "group" && node.type === "sequence" && node.children.every(runsNothing);
}

/** how a path flips between alliances: a neutral path never does, and every other path follows its alliance source. */
interface RouteFrame { readonly neutral: boolean; readonly identity: unknown }

/**
 * the bindings freeze an auto only when every path in it flips the same way:
 * all neutral, or all following one alliance source, across groups, both sides
 * of every Check and the autos it runs (Setlist requireOneFrame). The first
 * path in list order sets the frame; each of this auto's own steps that holds
 * a path of another frame gets the issue.
 */
function frameIssues(root: SetlistNode, ctx: ValidateCtx): AutoError[] {
  const issues: AutoError[] = [];
  let first: RouteFrame | null = null;
  const framesIn = (node: SetlistNode, open: ReadonlySet<string>): RouteFrame[] => {
    if (node.kind === "composer") {
      const route = ctx.composerRoute(node.composerId);
      return route ? [{ neutral: route.originAlliance === "neutral", identity: route.frameIdentity }] : [];
    }
    // a target is authored blue and mirrors for red, as a blue path does.
    if (node.kind === "to") return [{ neutral: false, identity: EDITOR_FRAME_IDENTITY }];
    if (node.kind === "setlist") {
      if (open.has(node.setlistId)) return [];
      const nested = ctx.setlistRoot(node.setlistId);
      return nested ? framesIn(nested, new Set(open).add(node.setlistId)) : [];
    }
    return innerNodes(node).flatMap((child) => framesIn(child, open));
  };
  const visit = (node: SetlistNode): void => {
    if (node.kind !== "composer" && node.kind !== "to" && node.kind !== "setlist") { innerNodes(node).forEach(visit); return; }
    const frames = framesIn(node, new Set([ctx.hostSetlistId]));
    first ??= frames[0] ?? null;
    const other = first && frames.find((frame) => frame.neutral !== first!.neutral || frame.identity !== first!.identity);
    if (first && other) {
      issues.push({
        nodeId: node.id, code: "route_frame_mismatch",
        message: other.identity !== first.identity
          ? "These paths use different runtime alliance sources. Use the same source for every path in the auto."
          : "Neutral paths cannot share an auto with paths that flip between alliances, on either side of a check or in an auto it runs: which of them meet would differ between alliances.",
      });
    }
  };
  visit(root);
  return issues;
}

function emptyAuto(root: SetlistNode): AutoError {
  return { nodeId: root.id, code: "empty_auto", message: "This auto has no steps. Add a step before exporting." };
}

function forEachNode(node: SetlistNode, visit: (node: SetlistNode) => void): void {
  visit(node);
  innerNodes(node).forEach((child) => forEachNode(child, visit));
}

function validateLegacyAuto(root: AutoNode, ctx: LegacyValidateCtx): AutoError[] {
  const lookup: AutoLookup = { autoRoot: ctx.autoRoot };
  const errors: AutoError[] = [];
  const visit = (node: AutoNode): void => {
    if (node.kind === "path" && !ctx.pathExists(node.pathId)) {
      errors.push({
        nodeId: node.id,
        code: "legacy_missing_path",
        message: node.pathId
          ? "This step points to a path that no longer exists. Pick a different path or delete the step."
          : "Pick a path for this step.",
      });
    }
    if (node.kind === "auto") {
      const nested = ctx.autoRoot(node.autoId);
      if (!nested) {
        errors.push({ nodeId: node.id, code: "legacy_missing_auto", message: "This step points to an auto that no longer exists. Pick a different auto or delete the step." });
      } else if (referenceCycle(ctx.hostAutoId, node.autoId, lookup)) {
        errors.push({ nodeId: node.id, code: "legacy_auto_cycle", message: "This auto would run itself, directly or through another auto, so it would never finish. Remove the step that loops back." });
      } else if (!isLinearAuto(nested, lookup)) {
        errors.push({
          nodeId: node.id,
          code: "legacy_nonlinear_auto",
          message: "Only simple autos (paths and waits, one after another) can be added inside another auto. Simplify that auto, or add its steps here directly.",
        });
      }
    }
    if (isGroup(node)) {
      if (node.type !== "sequential" && node.children.filter(isDriveLeaf).length > 1) {
        errors.push({
          nodeId: node.id,
          code: "legacy_concurrent_drive",
          message: "Two steps in this group both drive the robot. Only one step that drives can run at the same time; move one out of the group.",
        });
      }
      node.children.forEach(visit);
    }
  };
  visit(root);
  return errors;
}

/** `holder` is the nested auto whose own tree holds `node`; undefined for the validated auto. */
function validateNode(
  node: SetlistNode,
  ctx: ValidateCtx,
  errors: FoundIssue[],
  visitedDefinitions: Set<string>,
  activeDefinitions: Set<string>,
  holder: string | undefined,
): void {
  const report = (error: AutoError): void => {
    errors.push(holder === undefined ? error : { ...error, setlistId: holder });
  };
  if (node.kind === "composer") {
    const path = ctx.composerPath?.(node.composerId);
    if (path) {
      const calls = buildCommandCallMap(Object.values(ctx.namedCommands.byId), [...(ctx.sensors ?? NO_SENSORS).values()]);
      for (const { waypoint: _waypoint, ...check } of drivenPathChecks(path, ctx.language, ctx.sensors ?? NO_SENSORS, calls)) {
        report({ nodeId: node.id, ...check });
      }
    }
    for (const issue of runCommandIssues(node, { namedCommands: ctx.namedCommands, language: ctx.language, sensors: ctx.sensors, path })) {
      report({ nodeId: node.id, ...issue });
    }
    return;
  }
  if (node.kind === "to") {
    if (!node.code) {
      // the bindings refuse a target off the field as `to` is called (Composer.requireOnField).
      const bounds = routeFieldBounds(ctx.allianceGeometry);
      const off = offFieldAxis(node.x, node.y, bounds);
      if (off) report({ nodeId: node.id, code: "to_off_field", path: `nodes.${node.id}`, message: quantityText`This drive's target ${offFieldReason(off, bounds)}` });
    }
    for (const issue of runCommandIssues(node, { namedCommands: ctx.namedCommands, language: ctx.language, sensors: ctx.sensors, path: toRunPath(node) })) {
      report({ nodeId: node.id, ...issue });
    }
    return;
  }
  if (node.kind === "check") {
    for (const issue of checkIssues(node, { namedCommands: ctx.namedCommands, language: ctx.language, sensors: ctx.sensors })) {
      report({ nodeId: node.id, ...issue });
    }
    for (const lane of innerNodes(node)) validateNode(lane, ctx, errors, visitedDefinitions, activeDefinitions, holder);
    return;
  }
  if (node.kind === "command") {
    const command = ctx.namedCommands.byId[stepCommandId(node, Object.values(ctx.namedCommands.byId))];
    if (command) {
      const value = command.codeRefs[ctx.language];
      if (!value) {
        const lookupIssue = ctx.namedCommands.issues.find((issue) =>
          issue.commandId === command.id && issue.language === ctx.language);
        report({
          nodeId: node.id, code: "invalid_command_ref", language: ctx.language,
          path: lookupIssue?.path ?? `commands.${command.id}.codeRefs.${ctx.language}`,
          message: `This command is missing its ${languageLabel(ctx.language)} code name, or the name has characters that aren't allowed. Set it in Commands.`,
        });
      }
    }
    return;
  }
  if (node.kind === "wait") {
    if (!Number.isFinite(node.seconds) || node.seconds < 0) {
      report({ nodeId: node.id, code: "invalid_wait", message: "'Wait' needs a number of seconds, zero or more." });
    }
    return;
  }
  if (node.kind === "setlist") {
    if (activeDefinitions.has(node.setlistId) || visitedDefinitions.has(node.setlistId)) return;
    const nested = ctx.setlistRoot(node.setlistId);
    if (!nested) return;
    if (runsNothing(nested)) errors.push({ ...emptyAuto(nested), setlistId: node.setlistId });
    activeDefinitions.add(node.setlistId);
    validateNode(nested, ctx, errors, visitedDefinitions, activeDefinitions, node.setlistId);
    activeDefinitions.delete(node.setlistId);
    visitedDefinitions.add(node.setlistId);
    return;
  }
  if (node.kind !== "group") return;

  if (node.type === "deadline") {
    if (node.children.length === 0) {
      report({
        nodeId: node.id, code: "missing_deadline_leader",
        message: `'${groupLabel("deadline")}' needs a leader step. The first step in the group is the leader; add the step that should end the group at the top.`,
      });
    } else if (node.children.length === 1) {
      report({
        nodeId: node.id, code: "missing_deadline_companion",
        message: `'${groupLabel("deadline")}' needs at least one more step below the leader. Add a step to run alongside it, or remove the group.`,
      });
    }
  }
  if ((node.type === "parallel" || node.type === "race") && node.children.length < 2) {
    // export writes no concurrent group with fewer than two steps, in any language.
    report({
      nodeId: node.id, code: "invalid_group_arity",
      message: `'${groupLabel(node.type)}' needs at least two steps. Add a step to the group, or remove the group.`,
    });
  }
  if (node.type !== "sequence") {
    // export writes a group run alongside other steps as a named Setlist of its
    // own, so an empty "One after another" child becomes a Setlist with no steps.
    // A "One after another" group leaves out a member that runs nothing.
    for (const child of node.children) {
      if (runsNothing(child)) {
        report({
          nodeId: child.id, code: "empty_group",
          message: `'${groupLabel("sequence")}' has no steps. Add a step to the group, or remove the group.`,
        });
      }
    }
    validateConcurrent(node, ctx, report);
  }
  for (const child of node.children) {
    validateNode(child, ctx, errors, visitedDefinitions, activeDefinitions, holder);
  }
}

function validateConcurrent(node: Extract<SetlistNode, { kind: "group" }>, ctx: ValidateCtx, report: (error: AutoError) => void): void {
  const ownerships = node.children.map((child) => driveOwnership(child, ctx, new Set()));
  if (ownerships.filter((ownership) => ownership !== "none").length > 1) {
    report({
      nodeId: node.id, code: "concurrent_drive_ownership",
      message: "Two steps in this group both drive the robot (a command whose Drives the robot is not specified counts as driving). Only one step that drives can run at the same time; move one out of the group, or turn that command's Drives the robot off in Commands.",
    });
  }
  const seen = new Set<string>();
  for (const child of node.children) {
    const identities = collectReferenceIdentities(child, ctx, new Set());
    if ([...identities].some((identity) => seen.has(identity))) {
      report({
        nodeId: node.id, code: "concurrent_reference_reuse",
        message: "Two steps in this group use the same path, auto, or command. Steps that run at the same time must each use a different one; change or remove one of them.",
      });
      break;
    }
    identities.forEach((identity) => seen.add(identity));
  }
}

type Ownership = "none" | "drivetrain" | "unknown";

function driveOwnership(node: SetlistNode, ctx: ValidateCtx, active: Set<string>): Ownership {
  switch (node.kind) {
    case "composer":
    case "to":
      return "drivetrain";
    case "check": {
      const sides = innerNodes(node).map((lane) => driveOwnership(lane, ctx, active));
      if (sides.includes("unknown")) return "unknown";
      return sides.includes("drivetrain") ? "drivetrain" : "none";
    }
    case "command":
      return ctx.namedCommands.byId[stepCommandId(node, Object.values(ctx.namedCommands.byId))]?.driveOwnership ?? "unknown";
    case "wait":
      return "none";
    case "setlist": {
      if (active.has(node.setlistId)) return "unknown";
      const nested = ctx.setlistRoot(node.setlistId);
      if (!nested) return "unknown";
      const next = new Set(active); next.add(node.setlistId);
      return driveOwnership(nested, ctx, next);
    }
    case "group": {
      const children = node.children.map((child) => driveOwnership(child, ctx, active));
      if (children.includes("unknown")) return "unknown";
      return children.includes("drivetrain") ? "drivetrain" : "none";
    }
  }
}

function collectReferenceIdentities(node: SetlistNode, ctx: ValidateCtx, active: Set<string>): Set<string> {
  switch (node.kind) {
    // a run's own commands run as part of it, so they count as its identities.
    case "composer": return new Set([`composer:${node.composerId}`,
      ...(node.commands ?? []).flatMap((entry) => entry.commandId ? [`command:${entry.commandId}`] : [])]);
    // each drive to a target is its own route, so two of them share nothing but their commands.
    case "to": return new Set([`to:${node.id}`,
      ...(node.commands ?? []).flatMap((entry) => entry.commandId ? [`command:${entry.commandId}`] : [])]);
    case "check": {
      const result = new Set<string>();
      innerNodes(node).forEach((lane) => collectReferenceIdentities(lane, ctx, active).forEach((identity) => result.add(identity)));
      return result;
    }
    case "command": {
      const commandId = stepCommandId(node, Object.values(ctx.namedCommands.byId));
      return new Set([node.code && !commandId ? `code:${node.code.lang}:${node.code.text}` : `command:${commandId}`]);
    }
    case "wait": return new Set();
    case "setlist": {
      const result = new Set([`setlist:${node.setlistId}`]);
      if (active.has(node.setlistId)) return result;
      const nested = ctx.setlistRoot(node.setlistId);
      if (!nested) return result;
      const next = new Set(active); next.add(node.setlistId);
      collectReferenceIdentities(nested, ctx, next).forEach((identity) => result.add(identity));
      return result;
    }
    case "group": {
      const result = new Set<string>();
      node.children.forEach((child) =>
        collectReferenceIdentities(child, ctx, active).forEach((identity) => result.add(identity)));
      return result;
    }
  }
}

/** one issue per auto, step, kind and language; a driven path's checks, one per key. */
function dedupeErrors(errors: FoundIssue[]): FoundIssue[] {
  const seen = new Set<string>();
  return errors.filter((error) => {
    const key = `${error.setlistId ?? ""}\u0000${error.nodeId}\u0000${error.code}\u0000${error.language ?? ""}\u0000${error.key ?? ""}\u0000${error.path ?? ""}\u0000${error.runCommand ?? ""}`;
    if (seen.has(key)) return false;
    seen.add(key);
    return true;
  });
}
