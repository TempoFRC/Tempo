import type { QuantityText } from "../units/measurements";
import { buildCommandCallMap, type CommandCallMap, type EffectMap, type ResolvedEffect } from "../features/bindings/extensionResolve";
import { pathClears, runFootprintBindings } from "../features/autos/runFootprint";
import { NO_SENSORS, type SensorLookup, type SensorLookupEntry } from "../features/bindings/sensorLookup";
import { codeReferenceName, type FreshCommandPtrFactoryIdentifier } from "../features/robot/robotStore";
import type { PathProject, AutoProject } from "../workspace/projectStore";
import type { NamedCommandLookup, NamedCommandLookupEntry } from "../features/bindings/commandLookup";
import {
  MAX_SETLIST_TREE_DEPTH,
  MAX_SETLIST_TREE_NODES,
  CONDITION_KINDS,
  innerNodes,
  isKnownRunCommand,
  type CheckCondition,
  type RunCondition,
  type RunPhase,
  type RunStep,
  type SetlistGroupType,
  type SetlistNode, isRunStep, stepCommandId } from "../features/autos/tree";
import { toRunPath } from "../features/autos/toStep";
import type { Bias } from "../features/paths/pathEditorStore";
import { legNumber, sortRunCommands, type RunPath } from "../features/autos/runCommands";
import { commandAlias, cppCommandHandles, cppCommandOwners, cppSensorNames } from "../features/bindings/cppNames";
import { CPP_MACRO_NAMES } from "../features/bindings/cppMacros";
import type { Lang } from "../planner/types";
import type { ComposerRouteDefinition, SetlistRouteIssue } from "../features/autos/routeSummary";
import type { AllianceGeometry } from "../planner/allianceFrame";
import { pathRoute } from "../features/autos/pathRoute";
import { validateAuto, type AutoError } from "../features/autos/validate";
import { CODE_RESERVED_NAMES, codeNameConflict, codeNameIssue, pathCodeReferences, symbolWords } from "./codeName";
import type { GenerationIssue, GenerationResult } from "./generation";
import { workspacePoseLibrary, type PoseLibrary } from "./poseReferences";

export const MAX_AUTO_SOURCE_LENGTH = 256 * 1024;
export const MAX_AUTO_DEFINITIONS = 1024;

export interface AutoCodegenLookup {
  readonly allianceGeometry?: AllianceGeometry;
  readonly composer: (id: string) => PathProject | undefined;
  readonly setlist: (id: string) => AutoProject | undefined;
  readonly namedCommands: NamedCommandLookup;
  /** the sensors paths end early on; none when omitted. */
  readonly sensors?: SensorLookup;
  /** the saved waypoints a drive-to step's link names in code; the workspace's when omitted. */
  readonly poses?: PoseLibrary;
  /** Library's footprint effects, by command alias; without them no run's footprint is bound. */
  readonly effects?: EffectMap;
}

/** a Library command and the footprint effect robot code binds it to (`Tempo.commands().bind`). */
export interface FootprintBindingIr {
  readonly id: string;
  /** the name Library keys the effect by, which the binding is registered under. */
  readonly alias: string;
  readonly codeRefs: NamedCommandLookupEntry["codeRefs"];
  /** C++: the handle robot code passes the command by (cppCommandHandles). */
  readonly cppHandle?: string;
  readonly effect: ResolvedEffect;
}

export interface ComposerDefinitionIr {
  readonly kind: "composer";
  readonly id: string;
  readonly name: string;
  readonly symbol: string;
  readonly path: PathProject;
  readonly route: ComposerRouteDefinition;
}

export interface CommandReferenceIr {
  readonly id: string;
  /** display-only data; emitters never copy this field into executable source. */
  readonly label: string;
  readonly codeRefs: NamedCommandLookupEntry["codeRefs"];
  readonly driveOwnership: NamedCommandLookupEntry["driveOwnership"];
  readonly cppFactoryContract: NamedCommandLookupEntry["cppFactoryContract"];
}

/** a condition a run's command or a check reads; a sensor is written by its code name. */
export type ConditionIr =
  | { readonly kind: "progress"; readonly fraction: number }
  | { readonly kind: "matchTime"; readonly seconds: number }
  | { readonly kind: "sensor"; readonly sensor: SensorLookupEntry };

/** what an end-when command checks: a sensor, or a code name typed for a condition not in Sensors. */
export type EndConditionIr =
  | { readonly kind: "sensor"; readonly sensor: SensorLookupEntry }
  | { readonly kind: "typed"; readonly name: string };

/** one command of one run of a path, as code writes it. */
export interface RunCommandIr {
  readonly id: string;
  readonly phase: RunPhase;
  /** the leg it covers, counted from 1; null for the whole run. */
  readonly leg: number | null;
  readonly command?: CommandReferenceIr;
  /** C++: the handle robot code owns for `command` (cppCommandHandles). */
  readonly cppHandle?: string;
  readonly at?: ConditionIr;
  readonly from?: number;
  readonly to?: number;
  readonly end?: EndConditionIr;
  readonly seconds?: number;
}

export type AutoRunIr =
  | {
      readonly kind: "runComposer"; readonly definitionId: string; readonly symbol: string; readonly occurrenceId: string;
      /** this run's own commands, whole run first; absent when it has none. */
      readonly commands?: readonly RunCommandIr[];
    }
  | {
      /** a drive from wherever the robot is to one target, the Setlist's `to(target)`. */
      readonly kind: "runTo"; readonly occurrenceId: string;
      readonly x: number; readonly y: number;
      /** the heading to arrive at; null for a point, which keeps the robot's. */
      readonly headingRad: number | null;
      readonly bias: Bias | null;
      /** a target only robot code has, written as it is in place of the numbers. */
      readonly code?: string;
      /** the saved waypoint the target follows, written as its constant in place of the numbers while the library has it. */
      readonly poseId?: string;
      readonly commands?: readonly RunCommandIr[];
    }
  | { readonly kind: "runSetlist"; readonly definitionId: string; readonly symbol: string; readonly occurrenceId: string }
  | {
      readonly kind: "runCommand";
      readonly command: CommandReferenceIr;
      readonly occurrenceId: string;
      /** A fresh local receiving one invocation of command.codeRefs.cpp. */
      readonly cppResultSymbol: string;
    };

export type AutoStatementIr =
  | AutoRunIr
  | { readonly kind: "wait"; readonly seconds: number; readonly occurrenceId: string }
  | {
      readonly kind: "group";
      readonly groupType: SetlistGroupType;
      readonly children: readonly AutoRunIr[];
      readonly occurrenceId: string;
    }
  | {
      readonly kind: "when";
      readonly condition: Exclude<ConditionIr, { kind: "progress" }>;
      readonly yes: AutoRunIr;
      readonly no: AutoRunIr | null;
      readonly occurrenceId: string;
    };

export interface SetlistDefinitionIr {
  readonly kind: "setlist";
  readonly id: string;
  readonly name: string;
  readonly symbol: string;
  readonly projectId: string | null;
  readonly intermediate: boolean;
  readonly statements: readonly AutoStatementIr[];
}

export type AutoDefinitionIr = ComposerDefinitionIr | SetlistDefinitionIr;

export interface CppCommandIr {
  readonly id: string;
  readonly label: string;
  readonly alias: string;
  readonly factory: string;
  readonly handle?: string;
}

export interface AutoSourceUnitIr {
  readonly rootDefinitionId: string;
  /** the root project's root group node, which owns the whole authored region. */
  readonly rootNodeId: string;
  readonly definitions: readonly AutoDefinitionIr[];
  readonly semanticRevisionKey: string;
  readonly reservedSymbols: readonly string[];
  /** what path events and fail cases write where it is not their alias, from the command lookup (buildCommandCallMap). */
  readonly commandCalls: CommandCallMap;
  /** the sensors path legs end early on, by id. */
  readonly sensors: SensorLookup;
  /** the saved waypoints linked drive-to steps name. */
  readonly poses: PoseLibrary;
  /**
   * C++: every command of the project in the order it was created, with the
   * name path events call it by, its factory, and the name it is passed by
   * (cppCommandHandles).
   */
  readonly cppCommands: readonly CppCommandIr[];
  /**
   * the commands robot code binds to their footprint, in the order the source
   * meets them, each once: every command with a footprint effect a run adds
   * itself (runFootprintBindings), and where one of them is a Set, every
   * Clear the source's paths run as their own commands. Bindings are global
   * to robot code, so a bound Set carries into any path's legs that carry no
   * extension, as in the preview, until a Clear the robot knows ends it.
   */
  readonly footprints: readonly FootprintBindingIr[];
}

const LANGUAGE_NAMES: Readonly<Record<Lang, string>> = { java: "Java", python: "Python", cpp: "C++" };

function issue(
  code: string,
  ownerId: string,
  path: string,
  message: QuantityText,
  language?: GenerationIssue["language"],
): GenerationIssue {
  return { code, severity: "blocking", ownerId, path, message, language };
}

/** route issues that leave a step with nothing to run. */
const REFERENCE_ISSUE_CODES: ReadonlySet<string> = new Set<SetlistRouteIssue["code"] | "missing_run_command" | "missing_leg">([
  "missing_composer", "missing_setlist", "missing_command", "reference_cycle", "missing_run_command", "missing_leg",
]);

/**
 * validation issues the code still renders with. The editor holds Copy and
 * Save on them, and the autos file validates each auto for them.
 */
const RENDERED_ISSUE_CODES: ReadonlySet<string> = new Set([
  "invalid_command_ref", "route_frame_mismatch", "empty_auto", "empty_group", "to_off_field", "stop_command",
]);

function lowerCamel(value: string, fallback: string): string {
  const parts = symbolWords(value);
  const source = parts.length === 0 ? [fallback] : parts;
  const result = source[0].toLowerCase()
    + source.slice(1).map((part) => part[0].toUpperCase() + part.slice(1).toLowerCase()).join("");
  return /^[0-9]/.test(result) ? `_${result}` : result;
}

function snakeCase(value: string, fallback: string): string {
  const parts = symbolWords(value);
  const result = (parts.length === 0 ? [fallback] : parts).map((part) => part.toLowerCase()).join("_");
  return /^[0-9]/.test(result) ? `_${result}` : result;
}

/** A definition's default name: snake_case in Python, lowerCamel in Java and C++. */
export function defaultSymbol(value: string, fallback: string, language: Lang): string {
  return language === "python" ? snakeCase(value, fallback) : lowerCamel(value, fallback);
}

/**
 * names authored definitions in source in the language's own convention.
 * Exported so the code parser can allocate the very same symbols and map them back to ids.
 */
export class SymbolAllocator {
  private readonly used = new Set<string>();

  constructor(reserved: readonly string[] = [], private readonly language: Lang = "java") {
    reserved.forEach((value) => this.used.add(value));
  }

  allocate(value: string, fallback: string, exact = false): string {
    const base = exact ? value : defaultSymbol(value, fallback, this.language);
    let result = base;
    let suffix = 2;
    while (this.used.has(result)) result = `${base}_${suffix++}`;
    this.used.add(result);
    return result;
  }

  reserve(value: string): void {
    this.used.add(value);
  }

  names(): string[] {
    return [...this.used];
  }
}

type SourceDocument =
  | { kind: "composer"; document: PathProject }
  | { kind: "setlist"; document: AutoProject };

function autoSourceDocuments(lookup: AutoCodegenLookup, root: AutoProject): SourceDocument[] {
  const documents = new Map<string, SourceDocument>();
  const add = (value: SourceDocument): boolean => {
    const key = `${value.kind}:${value.document.id}`;
    if (documents.has(key) || documents.size > MAX_AUTO_DEFINITIONS) return false;
    documents.set(key, value);
    return true;
  };
  const path = (id: string): void => {
    const document = lookup.composer(id);
    if (document) add({ kind: "composer", document });
  };
  let visitedNodes = 0;
  const visit = (node: SetlistNode, depth: number): void => {
    if (++visitedNodes > MAX_SETLIST_TREE_NODES || depth > MAX_SETLIST_TREE_DEPTH) return;
    if (node.kind === "group" || node.kind === "check") innerNodes(node).forEach((child) => visit(child, depth + 1));
    else if (node.kind === "composer") path(node.composerId);
    else if (node.kind === "setlist") {
      const document = lookup.setlist(node.setlistId);
      if (document && add({ kind: "setlist", document })) visit(document.root, depth + 1);
    }
  };
  add({ kind: "setlist", document: root });
  visit(root.root, 0);
  return [...documents.values()];
}

/** every command's C++ handle, named around every sensor's C++ name (cppCommandHandles). */
function lookupHandles(lookup: Pick<AutoCodegenLookup, "namedCommands" | "sensors">): Map<string, string> {
  return cppCommandHandles(Object.values(lookup.namedCommands.byId), cppSensorNames([...(lookup.sensors ?? NO_SENSORS).values()]));
}

/**
 * robot references and API names reserved across an entire source unit. Every
 * command's C++ handle (cppCommandHandles), a member pointer robot code
 * declares, the member that owns its command (cppCommandOwners), and every macro the preprocessor would replace (CPP_MACRO_NAMES)
 * are reserved only for a C++ export; without a `language`, for every export.
 */
export function autoReservedSymbols(lookup: AutoCodegenLookup, root?: AutoProject, language?: Lang): string[] {
  // a call reserves the name it calls: a generated Python variable named after a command
  // function would rebind it. A sensor's code name is reserved for the same reason.
  const commandRefs = [
    ...Object.values(lookup.namedCommands.byId).flatMap((command) => Object.values(command.codeRefs)),
    ...[...(lookup.sensors ?? NO_SENSORS).values()].flatMap((sensor) => Object.values(sensor.codeRefs)),
  ].filter((value): value is string => typeof value === "string" && value.length > 0)
    .map(codeReferenceName);
  const cpp = language == null || language === "cpp" ? [...lookupHandles(lookup).values(),
    ...cppCommandOwners(Object.values(lookup.namedCommands.byId), cppSensorNames([...(lookup.sensors ?? NO_SENSORS).values()])).values(),
    ...CPP_MACRO_NAMES] : [];
  const documentRefs = root ? autoSourceDocuments(lookup, root).flatMap(value =>
    value.kind === "composer" ? pathCodeReferences(value.document) : runCommandNames(value.document.root)) : [];
  return [...commandRefs, ...cpp, ...documentRefs, ...CODE_RESERVED_NAMES];
}

/**
 * the names an auto's steps put into code besides Library's commands: a typed
 * End when, which generated code calls, and the code a code-only step runs.
 */
function runCommandNames(root: SetlistNode): string[] {
  const names: string[] = [];
  const visit = (node: SetlistNode): void => {
    if (node.kind === "command" && node.code) names.push(codeReferenceName(node.code.text));
    // a target in code is reserved by the name it starts with: `FieldConstants` of `FieldConstants.STATION`.
    if (node.kind === "to" && node.code) names.push(node.code.text.split(/\.|::|\(/)[0]);
    if (isRunStep(node)) {
      for (const entry of node.commands ?? []) {
        if (entry.phase === "endWhen" && !entry.untilSensor && entry.until?.trim()) names.push(codeReferenceName(entry.until.trim()));
      }
    }
    innerNodes(node).forEach(visit);
  };
  visit(root);
  return names;
}

/** a One after another group holding nothing, or only such groups: a Setlist of it would have no steps. */
function runsNothing(node: SetlistNode): boolean {
  return node.kind === "group" && node.type === "sequence" && node.children.every(runsNothing);
}

/** the id an intermediate Setlist definition gets for `node` inside `hostId`. */
export function intermediateDefinitionId(hostId: string, nodeId: string): string {
  return `intermediate:${hostId}:${nodeId}`;
}

/** splits an intermediate definition id back into its host and node. */
export function parseIntermediateDefinitionId(id: string, hostId: string): string | null {
  const prefix = `intermediate:${hostId}:`;
  return id.startsWith(prefix) ? id.slice(prefix.length) : null;
}

function definitionKey(kind: AutoDefinitionIr["kind"], id: string): string {
  return `${kind}:${id}`;
}

/**
 * build one failure-atomic semantic graph. Definitions are appended only after all of their
 * dependencies, so successful output is already in deterministic emission order. Symbols
 * avoid the names autoReservedSymbols reserves for `language`.
 */
export function buildAutoCodegenIr(
  root: AutoProject,
  lookup: AutoCodegenLookup,
  language?: Lang,
): GenerationResult<AutoSourceUnitIr> {
  if (JSON.stringify(root).length > MAX_AUTO_SOURCE_LENGTH) {
    return { ok: false, issues: [issue(
      "auto-output-limit", root.id, "document",
      `Routine source input exceeds ${MAX_AUTO_SOURCE_LENGTH} characters.`,
    )] };
  }

  const routeLookup = {
    hostSetlistId: root.id,
    allianceGeometry: lookup.allianceGeometry,
    composerRoute: (id: string) => {
      const value = lookup.composer(id);
      return pathRoute(value);
    },
    setlistRoot: (id: string) => lookup.setlist(id)?.root,
    namedCommands: lookup.namedCommands,
  };
  // AutoBuilder passes the same setlistName, so an issue here has the owner and
  // message the editor lists for it.
  const validation = validateAuto(root.root, {
    ...routeLookup,
    language: "java",
    setlistName: (id) => lookup.setlist(id)?.name,
  });
  const generationIssue = (value: AutoError): GenerationIssue => issue(
    value.code, value.nodeId, value.path ?? `nodes.${value.nodeId}`, value.message, value.language,
  );
  // only a broken reference stops the code from being written. An incompatible
  // route frame is about the robot on the field, not the code; it stays a
  // validation issue the editor shows and gates export on, while the code
  // itself renders so it can be edited. A Setlist with no steps renders the
  // same way, so its first steps can be typed into the code.
  const referenceIssues = validation.filter((value) => REFERENCE_ISSUE_CODES.has(value.code));
  if (referenceIssues.length > 0) {
    return { ok: false, issues: referenceIssues.map(generationIssue) };
  }
  // an issue of one language's names is checked again as that language is written.
  // a notice never stops the code.
  const structuralIssues = validation.filter((value) => !value.notice && !RENDERED_ISSUE_CODES.has(value.code) && value.language == null);
  if (structuralIssues.length > 0) {
    return { ok: false, issues: structuralIssues.map(generationIssue) };
  }

  const definitions: AutoDefinitionIr[] = [];
  const completed = new Map<string, AutoDefinitionIr>();
  const activeSetlists = new Set<string>();
  const reserved = autoReservedSymbols(lookup, root, language);
  const symbols = new SymbolAllocator(reserved, language);
  const reservedNames = new Set(reserved);
  for (const { document } of autoSourceDocuments(lookup, root)) {
    if (typeof document.codeName === "string" && document.codeName) symbols.reserve(document.codeName);
  }
  const claimedExactNames = new Set<string>();
  const failures: GenerationIssue[] = [];
  const intermediateCounts = new Map<string, number>();
  const cppHandles = lookupHandles(lookup);
  const definitionSymbol = (document: { id: string; name: string; codeName?: string }, fallback: string): string => {
    const message = codeNameIssue(document.codeName);
    if (message) failures.push(issue("invalid-code-name", document.id, "codeName", message));
    if (!document.codeName || message) return symbols.allocate(document.name, fallback);
    if (reservedNames.has(document.codeName) || claimedExactNames.has(document.codeName)) {
      failures.push(issue("duplicate-code-name", document.id, "codeName", codeNameConflict(document.codeName)));
    }
    claimedExactNames.add(document.codeName);
    return document.codeName;
  };
  let visitedNodes = 0;

  const checkNode = (node: SetlistNode, depth: number): boolean => {
    visitedNodes++;
    if (visitedNodes > MAX_SETLIST_TREE_NODES) {
      failures.push(issue("node_limit", node.id, `nodes.${node.id}`, `Routine contains more than ${MAX_SETLIST_TREE_NODES} nodes.`));
      return false;
    }
    if (depth > MAX_SETLIST_TREE_DEPTH) {
      failures.push(issue("depth_limit", node.id, `nodes.${node.id}`, `Routine nesting exceeds ${MAX_SETLIST_TREE_DEPTH}.`));
      return false;
    }
    return true;
  };

  const visitComposer = (id: string, ownerId: string): ComposerDefinitionIr | null => {
    const key = definitionKey("composer", id);
    const existing = completed.get(key);
    if (existing?.kind === "composer") return existing;
    const path = lookup.composer(id);
    const route = pathRoute(path);
    if (!path || !route) {
      const message = !id ? "Pick a path for this step."
        : path ? `${path.name} has no waypoints. Add waypoints to it or pick a different path.`
        : "This step points to a path that no longer exists. Pick a different path or delete the step.";
      failures.push(issue("missing_composer", ownerId, `nodes.${ownerId}`, message));
      return null;
    }
    const value: ComposerDefinitionIr = {
      kind: "composer", id, name: path.name,
      symbol: definitionSymbol(path, "composer"), path: structuredClone(path), route,
    };
    completed.set(key, value); definitions.push(value);
    return value;
  };

  let visitSetlist: (project: AutoProject) => SetlistDefinitionIr | null;
  let statementsForNode: (node: SetlistNode, depth: number, host: AutoProject) => AutoStatementIr[];

  const footprints = new Map<string, FootprintBindingIr>();
  const bindFootprints = (commands: readonly NamedCommandLookupEntry[]): void => {
    for (const command of commands) {
      if (footprints.has(command.id)) continue;
      footprints.set(command.id, { id: command.id, alias: commandAlias(command), codeRefs: command.codeRefs, effect: lookup.effects!.get(commandAlias(command))!,
        ...(cppHandles.has(command.id) ? { cppHandle: cppHandles.get(command.id)! } : {}) });
    }
  };
  const noteFootprint = (step: RunStep, path: RunPath): void => {
    if (lookup.effects) bindFootprints(runFootprintBindings(step, path, lookup.namedCommands, lookup.effects));
  };

  const runForNode = (node: SetlistNode, depth: number, host: AutoProject): AutoRunIr | null => {
    if (!checkNode(node, depth)) return null;
    switch (node.kind) {
      case "composer": {
        const definition = visitComposer(node.composerId, node.id);
        if (!definition) return null;
        const commands = node.commands?.length ? runCommandsFor(node, definition.path) : undefined;
        noteFootprint(node, definition.path);
        return {
          kind: "runComposer", definitionId: definition.id, symbol: definition.symbol, occurrenceId: node.id,
          ...(commands ? { commands } : {}),
        };
      }
      case "to": {
        if (node.code) {
          const { lang, text } = node.code;
          if (language != null && language !== lang) {
            failures.push(issue("code_only_language", node.id, `nodes.${node.id}`,
              `${text} is robot code in ${LANGUAGE_NAMES[lang]}. Set this drive's target on the field to write it in ${LANGUAGE_NAMES[language]}.`));
            return null;
          }
        } else if (!Number.isFinite(node.x) || !Number.isFinite(node.y) || (node.headingRad != null && !Number.isFinite(node.headingRad))) {
          failures.push(issue("invalid_target", node.id, `nodes.${node.id}`, "This drive's target must be a position on the field."));
          return null;
        }
        const commands = node.commands?.length ? runCommandsFor(node, toRunPath(node)) : undefined;
        noteFootprint(node, toRunPath(node));
        return {
          kind: "runTo", occurrenceId: node.id, x: node.x, y: node.y, headingRad: node.headingRad ?? null, bias: node.bias ?? null,
          ...(node.code ? { code: node.code.text } : node.poseId ? { poseId: node.poseId } : {}), ...(commands ? { commands } : {}),
        };
      }
      case "setlist": {
        const nested = lookup.setlist(node.setlistId);
        if (!nested) {
          failures.push(issue("missing_setlist", node.id, `nodes.${node.id}`, node.setlistId
            ? "This step points to an auto that no longer exists. Pick a different auto or delete the step."
            : "Pick an auto for this step."));
          return null;
        }
        const definition = visitSetlist(nested);
        return definition && {
          kind: "runSetlist", definitionId: definition.id, symbol: definition.symbol, occurrenceId: node.id,
        };
      }
      case "command": {
        const commandId = stepCommandId(node, Object.values(lookup.namedCommands.byId));
        if (node.code && !commandId) {
          // code only: written as it was read, in the language it was read from.
          const { lang, text } = node.code;
          if (language != null && language !== lang) {
            failures.push(issue("code_only_language", node.id, `nodes.${node.id}`,
              `${text} is robot code in ${LANGUAGE_NAMES[lang]}. Add it to Library to write this step in ${LANGUAGE_NAMES[language]}.`));
            return null;
          }
          return {
            kind: "runCommand",
            command: {
              id: `code:${node.id}`, label: text,
              codeRefs: { java: lang === "java" ? text : "", python: lang === "python" ? text : "", cpp: (lang === "cpp" ? text : "") as FreshCommandPtrFactoryIdentifier },
              driveOwnership: "unknown", cppFactoryContract: "fresh-frc2-command-ptr-per-occurrence",
            },
            occurrenceId: node.id,
            cppResultSymbol: symbols.allocate(`${text.replace(/\(\)$/, "")} command`, "commandOccurrence"),
          };
        }
        const bindingIssues = lookup.namedCommands.issues.filter((value) => value.language == null && value.commandId === commandId);
        if (bindingIssues.length > 0) {
          failures.push(...bindingIssues.map((value) => issue(value.code, value.commandId, value.path, value.message)));
          return null;
        }
        const command = lookup.namedCommands.byId[commandId];
        if (!command) {
          failures.push(issue("missing_command", node.id, `nodes.${node.id}`, commandId
            ? "This step points to a command that is no longer in Commands. Pick a different command or delete the step."
            : "Pick a command for this step."));
          return null;
        }
        return {
          kind: "runCommand",
          command: {
            id: command.id, label: command.label, codeRefs: command.codeRefs,
            driveOwnership: command.driveOwnership, cppFactoryContract: command.cppFactoryContract,
          },
          occurrenceId: node.id,
          cppResultSymbol: symbols.allocate(`${command.label} command`, "commandOccurrence"),
        };
      }
      case "wait":
      case "group":
      case "check":
        return intermediateFor(node, depth, host);
    }
  };

  const commandReference = (id: string, ownerId: string): CommandReferenceIr | null => {
    const bindingIssues = lookup.namedCommands.issues.filter((value) => value.language == null && value.commandId === id);
    if (bindingIssues.length > 0) {
      failures.push(...bindingIssues.map((value) => issue(value.code, value.commandId, value.path, value.message)));
      return null;
    }
    const command = lookup.namedCommands.byId[id];
    if (!command) {
      failures.push(issue("missing_run_command", ownerId, `nodes.${ownerId}.commands`, id
        ? "A command on this run is no longer in Commands. Pick a different command or delete it."
        : "Pick a command for each of this run's commands."));
      return null;
    }
    return {
      id: command.id, label: command.label, codeRefs: command.codeRefs,
      driveOwnership: command.driveOwnership, cppFactoryContract: command.cppFactoryContract,
    };
  };

  const sensorEntry = (id: string, ownerId: string): SensorLookupEntry | null => {
    const sensor = lookup.sensors?.get(id);
    if (!sensor) failures.push(issue("missing_sensor", ownerId, `nodes.${ownerId}`, id
      ? "This step checks a sensor that is no longer in Sensors. Pick a different sensor."
      : "Pick a sensor for this step to check."));
    return sensor ?? null;
  };

  const conditionFor = (condition: RunCondition, ownerId: string): ConditionIr | null => {
    if (!CONDITION_KINDS.has(condition.kind)) {
      failures.push(issue("unknown_condition", ownerId, `nodes.${ownerId}`, "This step uses a kind of condition this version of Tempo can't write."));
      return null;
    }
    if (condition.kind !== "sensor") return condition;
    const sensor = sensorEntry(condition.sensorId, ownerId);
    return sensor && { kind: "sensor", sensor };
  };

  // a run's commands in the order code writes them, each leg by its current number.
  const runCommandsFor = (node: RunStep, path: RunPath): RunCommandIr[] => {
    const out: RunCommandIr[] = [];
    for (const entry of sortRunCommands(node.commands ?? [], path)) {
      if (!isKnownRunCommand(entry)) {
        failures.push(issue("unknown_run_command", node.id, `nodes.${node.id}.commands`, "A command on this run is of a kind this version of Tempo can't write."));
        continue;
      }
      const leg = entry.leg == null ? null : legNumber(path, entry.leg);
      if (entry.leg != null && leg == null) {
        failures.push(issue("missing_leg", node.id, `nodes.${node.id}.commands`, "A command on this run is at a waypoint the path no longer has."));
        continue;
      }
      const value: { -readonly [K in keyof RunCommandIr]: RunCommandIr[K] } = { id: entry.id, phase: entry.phase, leg };
      if (entry.phase !== "endWhen" && entry.phase !== "giveUpAfter") {
        const command = commandReference(entry.commandId ?? "", node.id);
        if (!command) continue;
        value.command = command;
        const handle = cppHandles.get(command.id);
        if (handle) value.cppHandle = handle;
      }
      if (entry.phase === "at") {
        const at = entry.at && conditionFor(entry.at, node.id);
        if (!at) continue;
        value.at = at;
      }
      // a stored command to run as the window stops is a held issue (stop_command); no binding's `run` takes one.
      if (entry.phase === "during") {
        value.from = entry.from;
        value.to = entry.to;
      }
      if (entry.phase === "endWhen") {
        if (entry.untilSensor) {
          const sensor = sensorEntry(entry.untilSensor, node.id);
          if (!sensor) continue;
          value.end = { kind: "sensor", sensor };
        } else value.end = { kind: "typed", name: (entry.until ?? "").trim() };
      }
      if (entry.phase === "giveUpAfter") value.seconds = entry.seconds ?? 0;
      out.push(value);
    }
    return out;
  };

  const javaCategory = (value: AutoRunIr): "composer" | "setlist" | "command" =>
    value.kind === "runComposer" || value.kind === "runTo" ? "composer" : value.kind === "runSetlist" ? "setlist" : "command";

  const javaRepresentable = (values: readonly AutoRunIr[]): boolean => {
    if (values.length < 2) return false;
    const categories = values.map(javaCategory);
    if (categories.every((category) => category === categories[0])) return true;
    return values.length <= 4 && categories.slice(1).every((category) => category === categories[1]);
  };

  const intermediateFor = (node: SetlistNode, depth: number, host: AutoProject): AutoRunIr | null => {
    const id = intermediateDefinitionId(host.id, node.id);
    const key = definitionKey("setlist", id);
    let definition = completed.get(key) as SetlistDefinitionIr | undefined;
    if (!definition) {
      const kind = node.kind === "group" ? node.type : node.kind;
      const count = (intermediateCounts.get(kind) ?? 0) + 1;
      intermediateCounts.set(kind, count);
      const label = `${kind} ${count}`;
      const body = node.kind === "group" && node.type === "sequence"
        ? node.children.flatMap((child) => statementsForNode(child, depth + 1, host))
        : statementsForNode(node, depth + 1, host);
      definition = {
        kind: "setlist", id, name: `${host.name}: ${label}`,
        symbol: symbols.allocate(label, "step"),
        projectId: null, intermediate: true, statements: body,
      };
      completed.set(key, definition); definitions.push(definition);
    }
    return {
      kind: "runSetlist", definitionId: definition.id, symbol: definition.symbol, occurrenceId: node.id,
    };
  };

  statementsForNode = (node, depth, host) => {
    if (node.kind === "wait") {
      if (!checkNode(node, depth)) return [];
      if (!Number.isFinite(node.seconds) || node.seconds < 0) {
        failures.push(issue("invalid_wait", node.id, `nodes.${node.id}.seconds`, "Wait must be finite and non-negative."));
        return [];
      }
      return [{ kind: "wait", seconds: node.seconds, occurrenceId: node.id }];
    }
    if (node.kind === "check") {
      if (!checkNode(node, depth)) return [];
      if (node.keptSides) {
        failures.push(issue("unknown_check_side", node.id, `nodes.${node.id}`, "A side of this check holds a step of a kind this version of Tempo can't write."));
        return [];
      }
      const lane = (step: SetlistNode | null) => step == null ? null : runForNode(step, depth + 1, host);
      const yes = lane(node.yes), no = lane(node.no);
      const condition: CheckCondition = node.condition;
      const test = conditionFor(condition, node.id);
      if (!yes || !test || test.kind === "progress" || (node.no != null && !no)) return [];
      return [{ kind: "when", condition: test, yes, no, occurrenceId: node.id }];
    }
    if (node.kind === "group") {
      if (!checkNode(node, depth)) return [];
      if (node.type === "sequence") {
        // the Setlist's own steps are written straight in, and so is a group with fewer
        // than two members that run something; any other is `.sequence(...)` of those
        // members. An empty member runs nothing either way.
        const members = node.children.filter((child) => !runsNothing(child));
        if (depth === 0 || members.length < 2) {
          return node.children.flatMap((child) => statementsForNode(child, depth + 1, host));
        }
        const children = members.map((child) => runForNode(child, depth + 1, host)).filter((value): value is AutoRunIr => value != null);
        return [{ kind: "group", groupType: "sequence", children, occurrenceId: node.id }];
      }
      let children = node.children.map((child) => runForNode(child, depth + 1, host)).filter((value): value is AutoRunIr => value != null);
      if (!javaRepresentable(children)) {
        children = node.children.map((child) => intermediateFor(child, depth + 1, host)).filter((value): value is AutoRunIr => value != null);
      }
      if (children.length < 2) {
        failures.push(issue(
          node.type === "deadline" ? "missing_deadline_companion" : "invalid_group_arity",
          node.id, `nodes.${node.id}`, `${node.type} requires at least two steps.`,
        ));
      }
      return [{ kind: "group", groupType: node.type, children, occurrenceId: node.id }];
    }
    const run = runForNode(node, depth, host);
    return run ? [run] : [];
  };

  visitSetlist = (project) => {
    const key = definitionKey("setlist", project.id);
    const existing = completed.get(key);
    if (existing?.kind === "setlist") return existing;
    if (activeSetlists.has(project.id)) {
      failures.push(issue("reference_cycle", project.id, `setlists.${project.id}`, `Setlist reference cycle includes '${project.id}'.`));
      return null;
    }
    if (definitions.length >= MAX_AUTO_DEFINITIONS) {
      failures.push(issue("definition_limit", project.id, "definitions", `Routine contains more than ${MAX_AUTO_DEFINITIONS} definitions.`));
      return null;
    }
    activeSetlists.add(project.id);
    const statements = statementsForNode(project.root, 0, project);
    activeSetlists.delete(project.id);
    const value: SetlistDefinitionIr = {
      kind: "setlist", id: project.id, name: project.name,
      symbol: definitionSymbol(project, "setlist"), projectId: project.id,
      intermediate: false, statements,
    };
    completed.set(key, value); definitions.push(value);
    return value;
  };

  const rootDefinition = visitSetlist(root);
  if (definitions.length > MAX_AUTO_DEFINITIONS) {
    failures.push(issue("definition_limit", root.id, "definitions", `Routine contains more than ${MAX_AUTO_DEFINITIONS} definitions.`));
  }
  if (failures.length > 0 || !rootDefinition) return { ok: false, issues: failures };
  // Composers, then Setlists; within the Setlists, everything the root does not
  // own first, then the root's own intermediates, then the root, so the source the
  // document owns is one contiguous block at the end of the file.
  const order = (definition: AutoDefinitionIr): number => {
    if (definition.kind === "composer") return 0;
    if (definition.id === root.id) return 3;
    return parseIntermediateDefinitionId(definition.id, root.id) != null ? 2 : 1;
  };
  const orderedDefinitions = definitions.slice().sort((left, right) => order(left) - order(right));
  const semanticRevisionKey = orderedDefinitions.map((definition) => {
    if (definition.kind === "setlist") {
      const project = definition.projectId == null ? null : (definition.projectId === root.id ? root : lookup.setlist(definition.projectId));
      return `setlist:${definition.id}:${project?.semanticRevision ?? 0}`;
    }
    return `composer:${definition.id}:${definition.path.updatedAt}`;
  }).join("|");
  // a binding holds in all of robot code, so a bound Set carries into any path's legs that carry no
  // extension, as it does in the preview, until a Clear the robot knows ends it.
  if (lookup.effects && [...footprints.values()].some((binding) => binding.effect.kind === "set")) {
    bindFootprints(orderedDefinitions.flatMap((definition) => definition.kind === "composer"
      ? pathClears(definition.path, lookup.namedCommands, lookup.effects!) : []));
  }
  // a linked target is written by its waypoint's constant, which follows the waypoint's name and place in the library.
  const poses = lookup.poses ?? workspacePoseLibrary();
  const linked = new Set(orderedDefinitions.flatMap((definition) => definition.kind === "setlist"
    ? definition.statements.flatMap((statement) => {
      const runs = statement.kind === "group" ? statement.children : statement.kind === "when" ? [statement.yes, statement.no]
        : statement.kind === "wait" ? [] : [statement];
      return runs.flatMap((run) => run?.kind === "runTo" && run.poseId != null ? [run.poseId] : []);
    }) : []));
  const poseKey = linked.size === 0 ? "" : `|poses:${poses.poses.map((pose, index) => linked.has(pose.id) ? `${index}:${pose.id}:${pose.kind}:${pose.name}` : "").filter(Boolean).join(",")}`;
  return { ok: true, value: Object.freeze({
    rootDefinitionId: rootDefinition.id,
    rootNodeId: root.root.id,
    definitions: Object.freeze(orderedDefinitions),
    semanticRevisionKey: semanticRevisionKey + poseKey,
    reservedSymbols: Object.freeze(symbols.names()),
    commandCalls: buildCommandCallMap(Object.values(lookup.namedCommands.byId), [...(lookup.sensors ?? NO_SENSORS).values()]),
    sensors: lookup.sensors ?? NO_SENSORS,
    poses,
    cppCommands: Object.freeze(Object.values(lookup.namedCommands.byId).map((command) => Object.freeze({
      id: command.id, label: command.label, alias: commandAlias(command), factory: command.codeRefs.cpp.trim(),
      ...(cppHandles.has(command.id) ? { handle: cppHandles.get(command.id)! } : {}),
    }))),
    footprints: Object.freeze([...footprints.values()]),
  }) };
}
