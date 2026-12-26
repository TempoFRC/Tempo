import { joinQuantityText, type QuantityText } from "../../units/measurements";
import { languageLabel, type CommandCodeLanguage, type NamedCommandLookup, type NamedCommandLookupEntry } from "../bindings/commandLookup";
import { NO_SENSORS, type SensorLookup } from "../bindings/sensorLookup";
import { drivenPathChecks } from "../paths/pathChecks";
import { buildCommandCallMap, type EffectMap } from "../bindings/extensionResolve";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import { isLinearAuto, referenceCycle, type AutoLookup } from "./linearize";
import {
  summarizeSetlistRoute,
  type ComposerRouteDefinition,
  type SetlistRouteLookup,
} from "./routeSummary";
import { findNode, innerNodes, isDriveLeaf, isGroup, stepCommandId, type AutoNode, type RunCommand, type SetlistNode } from "./tree";
import { groupLabel } from "./labels";
import { checkIssues, runCommandIssues, runCommandPath } from "./runChecks";
import { EDITOR_FRAME_IDENTITY } from "./pathRoute";
import { toRunPath } from "./toStep";
import { RUN_EFFECT_PHASES, bindsFootprint, pathClears, plansWith, runFootprintBindings } from "./runFootprint";
import { commandAlias } from "../bindings/cppNames";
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
  /** Library's commands' footprint effects, which a drive's own commands are planned with; without them none is noted. */
  effects?: EffectMap;
  /**
   * every auto of the workspace, the validated one as edited, while robot code
   * registers autos by name for the auto chooser; absent while it does not.
   */
  registeredAutos?: readonly Pick<AutoProject, "id" | "name" | "folder" | "root">[];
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
  /** a note that does not stop export: saved data the load left out, or a way the robot plans otherwise than the preview. */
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
  const errors: FoundIssue[] = [...summarizeSetlistRoute(root, ctx).issues.map((issue) => namingPath(issue, root, ctx)), ...frameIssues(root, ctx)];
  if (runsNothing(root)) errors.push(emptyAuto(root));
  errors.push(...sharedName(root, ctx));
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

/** a step's path that exists with no waypoints, named in its issue, which otherwise reads as a path that is gone. */
function namingPath(issue: FoundIssue, root: SetlistNode, ctx: ValidateCtx): FoundIssue {
  if (issue.code !== "missing_composer") return issue;
  const holder = issue.setlistId === undefined ? root : ctx.setlistRoot(issue.setlistId);
  const node = holder ? findNode(holder, issue.nodeId) : null;
  const path = node?.kind === "composer" ? ctx.composerPath?.(node.composerId) : undefined;
  return path && path.waypoints.length === 0
    ? { ...issue, message: `${path.name} has no waypoints. Add waypoints to it or pick a different path.` } : issue;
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

/**
 * `Setlist.named(...)` registers each auto by its name. Every binding's
 * registry keeps one of two autos under one name that run the same, and
 * refuses two that differ as robot code starts (autoRegistry.json). The issue
 * names each auto of the name, by folder where any has one; it stops export
 * unless every auto of the name runs the same as this one (runsAlike).
 */
function sharedName(root: SetlistNode, ctx: ValidateCtx): AutoError[] {
  const host = ctx.registeredAutos?.find((auto) => auto.id === ctx.hostSetlistId);
  const same = host ? ctx.registeredAutos!.filter((auto) => auto.name === host.name) : [];
  if (!host || same.length < 2) return [];
  const where = same.some((auto) => auto.folder) ? ` (${same.map((auto) => auto.folder ? `${auto.folder}/${auto.name}` : auto.name).join(", ")})` : "";
  const count = same.length === 2 ? "Two" : String(same.length);
  if (same.every((auto) => auto.id === host.id || runsAlike(root, auto.root, ctx))) {
    return [{ nodeId: root.id, code: "duplicate_auto_name", notice: true,
      message: `${count} autos are named "${host.name}"${where} with the same steps, so the auto chooser on the robot lists the name once.` }];
  }
  return [{ nodeId: root.id, code: "duplicate_auto_name",
    message: `${count} autos are named "${host.name}"${where}, and the auto chooser on the robot takes one auto per name. Rename ${same.length === 2 ? "one of them" : "all but one"}.` }];
}

/**
 * whether two autos run the same as the registries compare them: the same
 * steps, and each command and check one object robot code passes in once. A
 * registry compares a command or a check by its object. Generated Java and
 * Python make a new one at each use of a method (`intake()`, `() -> ready()`);
 * a Java or Python field and a Python check are passed in once. C++ autos with
 * a command or a sensor check are taken to differ: C++ passes them on by
 * copy, which this comparison does not follow.
 */
function runsAlike(a: SetlistNode, b: SetlistNode, ctx: ValidateCtx): boolean {
  const steps = (node: SetlistNode) => JSON.stringify(node, (key, value) => key === "id" || key === "estDurationS" ? undefined : value);
  if (steps(a) !== steps(b)) return false;
  const lang = ctx.language;
  const method = (ref: string | undefined) => !ref || ref.endsWith("()");
  const command = (id: string | undefined) => lang !== "cpp" && !method(id ? ctx.namedCommands.byId[id]?.codeRefs[lang] : undefined);
  const check = (sensorId: string | undefined, typed?: string) => {
    const ref = sensorId ? ctx.sensors?.get(sensorId)?.codeRefs[lang] : typed?.trim();
    return lang === "python" ? !!ref : lang === "java" && !method(ref);
  };
  let once = true;
  forEachNode(a, (node) => {
    if (node.kind === "command") once &&= !node.code && command(stepCommandId(node, Object.values(ctx.namedCommands.byId)));
    if (node.kind === "check" && node.condition.kind === "sensor") once &&= check(node.condition.sensorId);
    if (node.kind === "composer" || node.kind === "to") {
      for (const entry of node.commands ?? []) {
        if (entry.commandId) once &&= command(entry.commandId);
        if (entry.at?.kind === "sensor") once &&= check(entry.at.sensorId);
        if (entry.phase === "endWhen") once &&= check(entry.untilSensor, entry.until);
      }
    }
  });
  return once;
}

/**
 * a note on each of a drive's own commands whose footprint code can't state
 * where the preview plans the drive with it (plansWith): code binds each
 * footprint the drive needs (runFootprintBindings) to one object robot code
 * holds, and a Java or Python method (`deploy()`) makes a new command at each
 * use. A path's own Clear that can't be bound is noted on the run's Sets it
 * would end.
 */
function unexportedFootprints(node: Extract<SetlistNode, { kind: "composer" | "to" }>, ctx: ValidateCtx): AutoError[] {
  const path = node.kind === "to" ? toRunPath(node) : ctx.composerPath?.(node.composerId);
  const effects = ctx.effects;
  if (!path || !effects) return [];
  const methods = runFootprintBindings(node, path, ctx.namedCommands, effects).filter((command) => !bindsFootprint(command, ctx.language));
  if (methods.length === 0) return [];
  const unbound = new Set(methods.map((command) => command.id));
  const clears = pathClears(path, ctx.namedCommands, effects).some((command) => unbound.has(command.id));
  const effectOf = (entry: RunCommand) => {
    const command = entry.commandId ? ctx.namedCommands.byId[entry.commandId] : undefined;
    return command ? effects.get(commandAlias(command)) : undefined;
  };
  const names = methods.map((command) => command.label).join(" and ");
  const candidates = (node.commands ?? []).filter((entry) => {
    const id = entry.commandId ? ctx.namedCommands.byId[entry.commandId]?.id : undefined;
    return id != null && (unbound.has(id) || clears && effectOf(entry)?.kind === "set");
  });
  // each command whose footprint the preview plans the drive with, or all of them where none does alone.
  const alone = candidates.filter((entry) => plansWith(node, path, ctx.namedCommands, effects, [entry]));
  const noted = alone.length > 0 ? alone : plansWith(node, path, ctx.namedCommands, effects, candidates) ? candidates : [];
  return noted.flatMap((entry) => {
    const command = ctx.namedCommands.byId[entry.commandId!];
    return [{ nodeId: node.id, code: "run_footprint_not_exported", notice: true, language: ctx.language, path: runCommandPath(node.id, entry.id), runCommand: entry.id,
      message: `The robot plans this drive without the footprint ${command.label} gives it, which the preview plans with: ${languageLabel(ctx.language)} code names ${names} by a method, which makes a new command at each use, and a footprint is bound to one command. Name ${methods.length === 1 ? "it" : "them"} by a field in Commands to export the footprint.` }];
  });
}

/**
 * a drive's own command with a footprint that code binds to an object another
 * Library command with another footprint names too: robot code keeps one
 * footprint per object, so the preview and the robot plan the drives apart.
 */
function sharedFootprintObjects(node: Extract<SetlistNode, { kind: "composer" | "to" }>, ctx: ValidateCtx): AutoError[] {
  const effects = ctx.effects;
  if (!effects || ctx.language === "cpp") return [];
  const library = Object.values(ctx.namedCommands.byId);
  const effectKey = (command: NamedCommandLookupEntry) => JSON.stringify(effects.get(commandAlias(command)) ?? null);
  const named = new Set<string>();
  return (node.commands ?? []).flatMap((entry) => {
    const command = entry.commandId ? ctx.namedCommands.byId[entry.commandId] : undefined;
    if (!command || !RUN_EFFECT_PHASES.has(entry.phase) || !effects.has(commandAlias(command)) || !bindsFootprint(command, ctx.language)) return [];
    const ref = command.codeRefs[ctx.language].trim();
    const other = library.find((candidate) => candidate.id !== command.id && candidate.codeRefs[ctx.language].trim() === ref && effectKey(candidate) !== effectKey(command));
    if (!other) return [];
    // one issue per pair, its names in Library's order, whichever of them the drive runs first.
    const [first, second] = library.indexOf(command) < library.indexOf(other) ? [command, other] : [other, command];
    if (named.has(`${first.id}\u0000${second.id}`)) return [];
    named.add(`${first.id}\u0000${second.id}`);
    return [{ nodeId: node.id, code: "shared_footprint_object", language: ctx.language, path: runCommandPath(node.id, entry.id), runCommand: entry.id,
      message: `${first.label} and ${second.label} are both ${ref} in ${languageLabel(ctx.language)} code but have different footprints, and robot code keeps one footprint per command. Give them different commands in Commands, or the same footprint.` }];
  });
}

/** a "One after another" group with no steps, in the names Simple names picks. */
const emptyGroup = (): string => `'${groupLabel("sequence")}' has no steps. Add a step to the group, or remove the group.`;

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
    // every binding refuses to build a route with no leg, which a lone start waypoint leaves it.
    if (path?.waypoints.length === 1) {
      report({ nodeId: node.id, code: "path_without_legs",
        message: `${path.name} has only a start waypoint. Add a waypoint to drive to, or pick a different path.` });
    }
    if (path) {
      const calls = buildCommandCallMap(Object.values(ctx.namedCommands.byId), [...(ctx.sensors ?? NO_SENSORS).values()]);
      for (const { waypoint: _waypoint, ...check } of drivenPathChecks(path, ctx.language, ctx.sensors ?? NO_SENSORS, calls)) {
        report({ nodeId: node.id, ...check });
      }
    }
    for (const issue of runCommandIssues(node, { namedCommands: ctx.namedCommands, language: ctx.language, sensors: ctx.sensors, path })) {
      report({ nodeId: node.id, ...issue });
    }
    for (const notice of [...unexportedFootprints(node, ctx), ...sharedFootprintObjects(node, ctx)]) report(notice);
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
    for (const notice of [...unexportedFootprints(node, ctx), ...sharedFootprintObjects(node, ctx)]) report(notice);
    return;
  }
  if (node.kind === "check") {
    for (const issue of checkIssues(node, { namedCommands: ctx.namedCommands, language: ctx.language, sensors: ctx.sensors })) {
      report({ nodeId: node.id, ...issue });
    }
    // export writes a side as a Setlist of its own, so a side of empty "One after another" groups has no steps.
    for (const lane of innerNodes(node)) {
      if (!runsNothing(lane)) continue;
      const steps = lane.kind === "group" && lane.children.length > 0 ? lane.children : [lane];
      for (const step of steps) report({ nodeId: step.id, code: "empty_group", message: emptyGroup() });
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
      if (runsNothing(child)) report({ nodeId: child.id, code: "empty_group", message: emptyGroup() });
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
