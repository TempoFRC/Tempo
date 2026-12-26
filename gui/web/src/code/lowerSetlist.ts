import { normalizeFactoryReferences } from "./factoryReferences";
import { quantizeDocument } from "../units/documentPrecision";
// setlist chain(s) -> AutoProject. The authored region holds the definitions the
// project owns: its own intermediates (the named Setlists the emitter mints for
// group children it does not write inline, such as waits and nested groups) and,
// last, its root. A symbol table
// allocated exactly the way the emitter allocates it maps every name back to
// the path, auto or command it stands for.
//
// A definition's calls are read in order, as the Setlist bindings apply them: a
// run's commands attach to the `drive` before them, `.at(n)` scopes the ones
// after it, and `.otherwise` completes the `.when` right before it. Each rule
// the bindings enforce as a call is written is refused here with their words.
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { uid, type Waypoint } from "../features/paths/pathEditorStore";
import type { NamedCommandLookup } from "../features/bindings/commandLookup";
import { NO_SENSORS, sensorWithCodeName, typedConditionName, type SensorLookup } from "../features/bindings/sensorLookup";
import { composerNumber, generateRoutineSource } from "./codegen";
import { poseNamed, workspacePoseLibrary, type PoseLibrary } from "./poseReferences";
import { SymbolAllocator, autoReservedSymbols, buildAutoCodegenIr, type AutoCodegenLookup, type AutoSourceUnitIr } from "./autoIr";
import type { GenerationResult } from "./generation";
import { SOURCE_KEYWORDS } from "./codeName";
import {
  CODE_ONLY_TEXT, MAX_RUN_COMMANDS, TARGET_CODE_TEXT, TO_LEG_ID, isRunStep, stepCommandId, type ToNode, type CodeOnlyRef, MAX_SETLIST_STRING_LENGTH, migrateSetlistTree,
  isLaneNode, sideOf, type CheckCondition, type CheckSide, type RunCommand, type RunCondition, type RunPhase, type RunStep, type SetlistGroupType, type SetlistNode,
} from "../features/autos/tree";
import { parseChain, type Call, type Expr, type Statement } from "./chain";
import { asConstruct, asFactory, asPoint, asPose, asRotation, asSeconds, asWaitSeconds, canonicalMethod, canonicalType, describeExpr, expectArity, expectNumber, expectString } from "./dialect";
import { biasOf, windowTakesOneCommand } from "./lowerComposer";
import type { Bias } from "../features/paths/pathEditorStore";
import { CodeError, retiredRunCall, closestSpotRemoved, renamedCall, unknownName } from "./errors";
import { keepNumber } from "./preserve";
import { storedNumber } from "../units/measurements";
import type { CodeLang, LineRange, ParseOutcome } from "./types";
import { declarationCodeName, refreshNamedSource } from "./declarationName";
import { runPath, type RunPath } from "../features/autos/runCommands";
import { cppCommandHandles, cppSensorNames } from "../features/bindings/cppNames";
import { DEFAULT_WPILIB_YEAR, type WpilibYear } from "./wpilibNames";

export interface AutoParseContext {
  readonly current: AutoProject;
  readonly paths: Record<string, PathProject>;
  readonly autos: Record<string, AutoProject>;
  readonly commands: NamedCommandLookup;
  /** the sensors checks and end conditions name, whose code names are reserved like the commands'. */
  readonly sensors?: SensorLookup;
  /** the WPILib season the code compiles against, which spells C++ times; 2026 when absent. */
  readonly year?: WpilibYear;
  /**
   * names the surrounding file defines, such as another definition's Setlist:
   * a step naming one is not a command robot code has, so it is never read as
   * code only.
   */
  readonly defined?: ReadonlySet<string>;
  /** the saved waypoints a `to(...)` target may name by their constants; the workspace's when absent. */
  readonly poses?: PoseLibrary;
}

/**
 * a parsed auto, and the waypoints of each path a `.at(n)` in it names that
 * lacked waypoint ids: commands are stored by their waypoint's id, so these
 * ids belong in the path with the auto.
 */
export type AutoParseOutcome = ParseOutcome<AutoProject> & { readonly pathWaypoints?: Readonly<Record<string, Waypoint[]>> };

const r = composerNumber;
/** a length as a waypoint's `to(...)` writes it, to the millimeter. */
const meters = (value: number) => storedNumber(value, 3);

const STATEMENT_CALLS: Readonly<Record<CodeLang, readonly string[]>> = {
  java: ["drive", "to", "then", "sequence", "parallel", "race", "deadline", "wait", "when", "otherwise"],
  python: ["drive", "to", "then", "sequence", "parallel", "race", "deadline", "wait", "when", "otherwise"],
  cpp: ["drive", "to", "then", "sequence", "parallel", "race", "deadline", "wait", "when", "otherwise"],
};

const RUN_CALLS: Readonly<Record<CodeLang, readonly string[]>> = {
  java: ["at", "runBefore", "run", "runAfter", "endWhen", "giveUpAfter", "runOnFailure"],
  python: ["at", "run_before", "run", "run_after", "end_when", "give_up_after", "run_on_failure"],
  cpp: ["at", "run_before", "run", "run_after", "end_when", "give_up_after", "run_on_failure"],
};

/** a run's command calls by their Java names. */
const RUN_PHASE_OF: Readonly<Record<string, RunPhase>> = {
  runBefore: "before", run: "at", runAfter: "after",
  endWhen: "endWhen", giveUpAfter: "giveUpAfter", runOnFailure: "onFailure",
};

/** how each language writes a new Setlist, for the messages that ask for one. */
const SETLIST_DEFINITION: Readonly<Record<CodeLang, string>> = {
  java: "Setlist name = Setlist.named(\"...\")",
  python: "name = Setlist.named(\"...\")",
  cpp: "auto name = tempo::Setlist::named(\"...\");",
};

/** how each language creates a Setlist, given its quoted name. */
const SETLIST_FACTORY: Readonly<Record<CodeLang, (name: string) => string>> = {
  java: (name) => `Setlist.named(${name})`,
  python: (name) => `Setlist.named(${name})`,
  cpp: (name) => `tempo::Setlist::named(${name})`,
};

/** what a closest spot drive's refusal suggests in its place. */
const DRIVE_A_PATH = "Drive a path instead.";

/** how each language writes a half-second wait, for the messages that ask for one. */
export function waitExample(lang: CodeLang, year: WpilibYear = DEFAULT_WPILIB_YEAR): string {
  if (lang === "java") return ".wait(Seconds.of(0.5))";
  if (lang === "python") return ".wait(0.5)";
  return `.wait(${year === "2027" ? "wpi::units" : "units"}::second_t{0.5})`;
}

/** the conditions measured along the drive to one waypoint; the editor writes progress of these. */
const LEG_CONDITIONS = new Set(["progress", "remaining", "passed", "entered", "exited"]);

/**
 * the bindings' refusals as a call is written, in their words
 * (tests/fixtures/api/setlistMessages.json, callTime).
 */
export const SETLIST_REFUSALS = {
  noDrive: "A run's commands follow .drive(path); write .drive(path) first.",
  atFromOne: (n: number) => `.at(n) counts waypoints from 1; got ${n}.`,
  legOnlyCondition: (kind: string) => `${article(kind, true)} ${kind} condition is measured along the drive to one waypoint; pick the waypoint with .at(n) first.`,
  always: "An always condition has no moment to run a command at.",
  otherwiseAfterWhen: ".otherwise(...) follows .when(...) directly.",
  whenCondition: (kind: string) => `.when(...) checks its condition once, off any path, so it takes a match time or a when condition; got ${article(kind, false)} ${kind} condition.`,
  giveUp: "A give-up time must be positive and finite.",
  waitDuration: "Wait duration must be finite and non-negative.",
} as const;

/** "a" or "an" before a condition kind, as the bindings' messages write it. */
function article(kind: string, capital: boolean): string {
  const word = /^[aeiou]/.test(kind) ? "an" : "a";
  return capital ? word[0].toUpperCase() + word.slice(1) : word;
}

/**
 * a static Setlist factory call, `Setlist.sequence("x")` or
 * `tempo::Setlist::sequence("x")`, refused with the named factory call for the
 * same name. The error leaves the code editable.
 */
function refuseStaticFactory(expr: Expr, lang: CodeLang): void {
  if (expr.kind !== "chain" || expr.receiver == null || canonicalType(expr.receiver) !== "Setlist") return;
  const factory = expr.calls[0];
  if (factory == null || canonicalMethod(factory.name) !== "sequence") return;
  const argument = factory.args[0];
  const name = argument?.kind === "string" ? JSON.stringify(argument.value) : "\"Name\"";
  throw new CodeError(factory.line, `Setlist has no static sequence factory; create one with \`${SETLIST_FACTORY[lang](name)}\`.`);
}

/** symbol -> id, per kind, spelled the way the emitter spelled them. */
export interface AutoSymbols {
  readonly paths: ReadonlyMap<string, string>;
  readonly autos: ReadonlyMap<string, string>;
  readonly commands: ReadonlyMap<string, string>;
}

/**
 * replays the emitter's allocation over the current document (so every symbol
 * the file already uses resolves exactly), then continues it over the rest of
 * the registries so a name the file does not use yet resolves too.
 */
export function autoSymbols(ctx: AutoParseContext, lang: CodeLang, current?: GenerationResult<AutoSourceUnitIr>): AutoSymbols {
  const lookup: AutoCodegenLookup = {
    composer: (id) => ctx.paths[id],
    setlist: (id) => ctx.autos[id],
    namedCommands: ctx.commands,
    sensors: ctx.sensors,
    poses: ctx.poses,
  };
  const paths = new Map<string, string>();
  const autos = new Map<string, string>();
  const commands = new Map<string, string>();
  const allocator = new SymbolAllocator(autoReservedSymbols(lookup, ctx.current, lang), lang);
  const ir = current ?? buildAutoCodegenIr(ctx.current, lookup, lang);
  if (ir.ok) {
    for (const definition of ir.value.definitions) {
      if (definition.kind === "composer") {
        paths.set(definition.symbol, definition.id);
        allocator.reserve(definition.symbol);
      } else {
        allocator.reserve(definition.symbol);
        if (definition.projectId != null && definition.projectId !== ctx.current.id) autos.set(definition.symbol, definition.projectId);
      }
    }
  }
  const mapped = new Set([...paths.values(), ...autos.values()]);
  for (const path of Object.values(ctx.paths)) {
    if (!mapped.has(path.id)) paths.set(allocator.allocate(path.codeName || path.name, "composer", Boolean(path.codeName)), path.id);
  }
  for (const auto of Object.values(ctx.autos)) {
    if (auto.id === ctx.current.id || mapped.has(auto.id)) continue;
    autos.set(allocator.allocate(auto.codeName || auto.name, "setlist", Boolean(auto.codeName)), auto.id);
  }
  for (const command of Object.values(ctx.commands.byId)) {
    const ref = command.codeRefs[lang];
    if (ref && !commands.has(ref)) commands.set(ref, command.id);
  }
  return { paths, autos, commands };
}

/** one call chained onto a definition (`.drive(...)`, `.run(0, 1, ...)`, `.parallel(...)`), with its lines. */
interface Item {
  readonly call: Call;
  readonly line: number;
  readonly endLine: number;
  /** C++: the line of the `auto x = ...;` declaration each moved symbol came from. */
  readonly declarations: ReadonlyMap<string, number>;
}

interface Definition {
  readonly symbol: string;
  readonly name: string;
  /** a `Setlist.named(...)` auto; an unnamed one is a piece of the auto after it. */
  readonly named: boolean;
  readonly line: number;
  endLine: number;
  readonly items: Item[];
}

/** A C++ `auto x = <expr>;` local: what `std::move(x)` or `x.get()` stands for. */
interface Binding {
  readonly expr: Expr;
  readonly line: number;
  /** a `static` local, which outlives the function that declares it. */
  readonly isStatic: boolean;
}

/** a Setlist's name arguments, or none for an unnamed one, and the step calls chained onto it. */
interface SetlistHead {
  readonly args: Expr[];
  readonly named: boolean;
  readonly line: number;
  readonly rest: Call[];
}

/**
 * `Setlist.named("x")` (Java), `Setlist.named("x")` (Python) or `tempo::Setlist::named("x")`
 * (C++), or an unnamed piece, `new Setlist()`, `Setlist()` or `tempo::Setlist()`, with any
 * calls chained after it.
 */
function setlistHead(expr: Expr): SetlistHead | null {
  if (expr.kind !== "chain") return null;
  // Java's `new Setlist()`.
  if (expr.receiver == null && expr.head?.kind === "construct" && expr.head.form === "new" && canonicalType(expr.head.type) === "Setlist") {
    return { args: expr.head.args, named: false, line: expr.head.line, rest: expr.calls };
  }
  const first = expr.calls[0];
  if (first == null) return null;
  // Python's `Setlist()` and C++'s `tempo::Setlist()`.
  const qualified = expr.receiver == null ? first.name : `${expr.receiver}.${first.name}`;
  if (expr.head == null && first.name === "Setlist" && canonicalType(qualified) === "Setlist") {
    return { args: first.args, named: false, line: first.line, rest: expr.calls.slice(1) };
  }
  if (expr.receiver == null || canonicalType(expr.receiver) !== "Setlist" || first.name !== "named") return null;
  return { args: first.args, named: true, line: first.line, rest: expr.calls.slice(1) };
}

function readDefinitions(statements: Statement[], lang: CodeLang, previousRoot: string): { definitions: Definition[]; bindings: Map<string, Binding> } {
  const definitions: Definition[] = [];
  const bySymbol = new Map<string, Definition>();
  const bindings = new Map<string, Binding>();
  let pendingDeclarations = new Map<string, number>();
  const rootDeclaration = statements.filter((statement) => statement.kind === "declaration" && setlistHead(statement.value) != null).at(-1);
  for (const statement of statements) {
    if (statement.kind === "declaration") {
      const head = setlistHead(statement.value);
      if (head != null) {
        if (head.named && head.args.length !== 1) {
          throw new CodeError(head.line, `\`Setlist.named\` takes 1 argument, its name, not ${head.args.length}.`);
        }
        if (!head.named && head.args.length !== 0) {
          throw new CodeError(head.line, `An unnamed Setlist takes no arguments; name an auto with \`${SETLIST_FACTORY[lang]("\"...\"")}\`.`);
        }
        const name = head.named ? expectString(head.args[0], "The Setlist name") : "";
        const definition: Definition = { symbol: statement.name, name, named: head.named, line: statement.line, endLine: statement.endLine, items: [] };
        for (const call of head.rest) {
          definition.items.push({ call, line: call.line, endLine: call.endLine, declarations: new Map() });
        }
        definitions.push(definition);
        bySymbol.set(statement.name, definition);
        continue;
      }
      refuseStaticFactory(statement.value, lang);
      if (lang !== "cpp") {
        throw new CodeError(statement.line, `Expected \`${SETLIST_DEFINITION[lang].replace("name", statement.name)}\` here, not ${describeExpr(statement.value)}.`);
      }
      bindings.set(statement.name, { expr: statement.value, line: statement.line, isStatic: statement.isStatic === true });
      pendingDeclarations.set(statement.name, statement.line);
      continue;
    }
    const expr = statement.expr;
    if (expr.kind !== "chain" || expr.receiver == null) {
      throw new CodeError(statement.line, `Expected a Setlist statement here, not ${describeExpr(expr)}.`);
    }
    if (lang !== "cpp") {
      throw new CodeError(statement.line, `Expected a \`${SETLIST_DEFINITION[lang]}\` definition here. In ${lang === "java" ? "Java" : "Python"} the steps chain onto the definition.`);
    }
    const renamedRoot = expr.receiver === previousRoot && rootDeclaration?.kind === "declaration"
      ? bySymbol.get(rootDeclaration.name) : undefined;
    const definition = bySymbol.get(expr.receiver) ?? renamedRoot;
    if (definition == null) {
      throw new CodeError(statement.line, `\`${expr.receiver}\` isn't a Setlist defined above. Define it with \`auto ${expr.receiver} = tempo::Setlist::named("...");\` first.`);
    }
    // a statement's first call carries the locals declared for it; a run's commands may chain after it.
    expr.calls.forEach((call, index) => {
      definition.items.push({
        call, line: index === 0 ? statement.line : call.line, endLine: index === expr.calls.length - 1 ? statement.endLine : call.endLine,
        declarations: index === 0 ? pendingDeclarations : new Map(),
      });
    });
    definition.endLine = statement.endLine;
    pendingDeclarations = new Map();
  }
  return { definitions, bindings };
}

type Draft = SetlistNode;

interface Lowering {
  readonly ctx: AutoParseContext;
  readonly lang: CodeLang;
  readonly symbols: AutoSymbols;
  readonly intermediates: ReadonlyMap<string, Definition>;
  readonly bindings: ReadonlyMap<string, Binding>;
  /** the C++ locals a step moved or borrowed. */
  readonly used: Set<string>;
  readonly ranges: Map<Draft, LineRange>;
  /** paths whose waypoints lacked ids when a `.at(n)` named them, with the ids given them here. */
  readonly pathWaypoints: Map<string, Waypoint[]>;
}

function nothingNamed(line: number, name: string, lowering: Lowering): CodeError {
  const { symbols } = lowering;
  const parts: string[] = [];
  const list = (label: string, values: Iterable<string>) => {
    const names = [...values];
    if (names.length > 0) parts.push(`${label}: ${names.join(", ")}.`);
  };
  list("Paths in this project", symbols.paths.keys());
  list("Autos", symbols.autos.keys());
  list("Commands", symbols.commands.keys());
  return new CodeError(line, `No path, auto, or command is named ${name}. ${parts.join(" ")}`.trim());
}

/**
 * a step that runs a command robot code has and Library does not: a Java or
 * Python field or method, or a C++ command factory, kept as code only. A
 * keyword or a sensor's code name is no command, so it stays unknown.
 */
function codeOnlyStep(text: string, lowering: Lowering): Extract<Draft, { kind: "command" }> | null {
  const { lang, ctx } = lowering;
  if (!CODE_ONLY_TEXT.test(text) || text.length > MAX_SETLIST_STRING_LENGTH || SOURCE_KEYWORDS[lang].has(text.replace(/\(\)$/, ""))) return null;
  if (sensorWithCodeName(ctx.sensors ?? NO_SENSORS, text, lang) || ctx.defined?.has(text.replace(/\(\)$/, ""))) return null;
  return { kind: "command", id: "", commandId: "", code: { lang, text } };
}

/** how a `to(...)` target is written, for the messages that ask for one. */
const TO_FORMS = "x, y and an optional heading, a Pose2d, a Translation2d or a saved waypoint's constant, each with an optional Bias.toward(direction, reach) last, or the name robot code has for the target";

/**
 * the target of a Setlist's `to(...)`, `Step.to(...)` or an inline
 * `Tempo.to(...)`: the forms a Composer waypoint takes, the constant of a
 * saved waypoint, which links the step to it, or a name robot code has for a
 * pose, a point or a supplier, kept as code only.
 */
function toStepOf(call: Call, what: string, lowering: Lowering): ToNode {
  const { lang } = lowering;
  const keywords = new Map<string, Expr>();
  const positional: Expr[] = [];
  for (const arg of call.args) {
    if (arg.kind !== "keywordArg") { positional.push(arg); continue; }
    if (!["y", "heading", "bias"].includes(arg.name) || keywords.has(arg.name)) {
      throw new CodeError(arg.line, `${what} has no ${arg.name} argument. It takes ${TO_FORMS}.`);
    }
    keywords.set(arg.name, arg.value);
  }
  let bias: Bias | null = null;
  const biasArg = keywords.get("bias") ?? (positional.length > 1 && biasOf(positional[positional.length - 1]) ? positional.pop() : undefined);
  if (biasArg) {
    bias = biasOf(biasArg);
    if (!bias) throw new CodeError(biasArg.line, `${what} takes its bias as Bias.toward(direction, reach), not ${describeExpr(biasArg)}.`);
  }
  if (keywords.has("y")) positional.splice(1, 0, keywords.get("y")!);
  if (keywords.has("heading")) {
    if (positional.length !== 2) throw new CodeError(call.line, `${what} takes a heading after x and y.`);
    positional.push(keywords.get("heading")!);
  }
  const node = (target: { x: number; y: number; heading?: number }): ToNode => {
    if (target.heading != null && !Number.isFinite(target.heading)) {
      throw new CodeError(call.line, `[Tempo] a waypoint heading must be a finite angle; got ${target.heading}`);
    }
    return { kind: "to", id: "", x: target.x, y: target.y, ...(target.heading == null ? {} : { headingRad: target.heading }), ...(bias ? { bias } : {}) };
  };
  const geometry = positional[0] ? asConstruct(positional[0])?.type : undefined;
  // Python's `to(point, heading)`: a point or a pose, then the heading to arrive at.
  if (positional.length === 2 && (geometry === "Pose2d" || geometry === "Translation2d")) {
    const at = geometry === "Pose2d" ? asPose(positional[0], "The target pose") : asPoint(positional[0], "The target point");
    return node({ x: at.x, y: at.y, heading: asRotation(positional[1], "The heading") });
  }
  if (positional.length === 2 || positional.length === 3) {
    const x = expectNumber(positional[0], "The x coordinate"), y = expectNumber(positional[1], "The y coordinate");
    return node(positional.length === 3 ? { x, y, heading: asRotation(positional[2], "The heading") } : { x, y });
  }
  if (positional.length !== 1) throw new CodeError(call.line, `${what} takes ${TO_FORMS}.`);
  const target = positional[0];
  const construct = asConstruct(target);
  if (construct?.type === "Pose2d") return node(asPose(target, "The target pose"));
  if (construct?.type === "Translation2d") return node(asPoint(target, "The target point"));
  // a name, a member of one, or a method call with no arguments: the target lives in robot code.
  // a C++ call names a free function: a receiver there may be a namespace or an object, which read alike.
  const written = target.kind === "name" ? target.name
    : target.kind === "chain" && target.head == null && target.calls.length === 1 && target.calls[0].args.length === 0
      && (target.receiver == null || lang !== "cpp")
      ? `${target.receiver == null ? "" : `${target.receiver}.`}${target.calls[0].name}()` : null;
  if (written == null || !TARGET_CODE_TEXT.test(written) || written.length > MAX_SETLIST_STRING_LENGTH
    || SOURCE_KEYWORDS[lang].has(written.replace(/\(\)$/, ""))) {
    throw new CodeError(target.line, `${what} takes ${TO_FORMS}, not ${describeExpr(target)}. Name a function in robot code and pass its name.`);
  }
  const saved = target.kind === "name" ? poseNamed(lowering.ctx.poses ?? workspacePoseLibrary(), written, lang) : undefined;
  if (saved) return { ...node({ x: saved.x, y: saved.y, heading: saved.headingRad }), poseId: saved.id };
  if (bias) throw new CodeError(biasArg!.line, `The editor reads a bias after a target written as numbers, a Pose2d, a Translation2d or a saved waypoint's constant, not after ${written}.`);
  return { kind: "to", id: "", x: 0, y: 0, code: { lang, text: written } };
}

/**
 * `Tempo.to(target)` (Java, Python) or `tempo::Tempo::to(target)` (C++) passed
 * to `drive(...)`: the route `to(target)` is, so it reads as that step. A
 * route with more calls after `to` is more than one leg from the robot's
 * pose, which no step holds, and is refused on its line.
 */
function inlineTo(expr: Expr): Call | null {
  if (expr.kind !== "chain" || expr.receiver == null || canonicalType(expr.receiver) !== "Tempo" || expr.calls.length === 0) return null;
  if (canonicalMethod(expr.calls[0].name) !== "to") return null;
  if (expr.calls.length > 1) {
    throw new CodeError(expr.calls[1].line, "A route from the robot's pose with more than one waypoint has no step in the editor. Drive to one target with `.to(target)`, or keep the route in your robot code.");
  }
  return expr.calls[0];
}

/** `Step.drive(path)` (Java, Python) or `tempo::Step::drive(path)` (C++), with the run's commands after it. */
function stepDrive(expr: Expr, method = "drive"): Extract<Expr, { kind: "chain" }> | null {
  return expr.kind === "chain" && expr.receiver != null && canonicalType(expr.receiver) === "Step"
    && expr.calls.length > 0 && canonicalMethod(expr.calls[0].name) === method ? expr : null;
}

/** what a run argument stands for: a leaf node, or the node an intermediate definition lowers to. */
function resolveRun(expr: Expr, item: Item, lowering: Lowering): { node: Draft; from: number | null } {
  const { symbols, lang } = lowering;
  if (expr.kind === "chain" && expr.receiver === "Step" && expr.calls.length === 1 && expr.calls[0].name === "of") {
    throw new CodeError(expr.line, "`Step.of` is not part of the API; pass the command directly.");
  }
  const stepTo = stepDrive(expr, "to");
  if (stepTo != null) {
    const [to, ...rest] = stepTo.calls;
    const node = toStepOf(to, "`Step.to(...)`", lowering);
    const run = new RunReader(node, lowering);
    for (const call of rest) run.read(call);
    run.finish();
    lowering.ranges.set(node, { from: item.line, to: item.endLine });
    return { node, from: item.line };
  }
  const step = stepDrive(expr);
  if (step != null) {
    const [drive, ...rest] = step.calls;
    expectArity(drive, 1, "Step.drive");
    const { node, from } = resolveRun(drive.args[0], item, lowering);
    if (node.kind === "command" && node.code) throw nothingNamed(drive.line, node.code.text, lowering);
    if (!isRunStep(node)) throw new CodeError(drive.line, "`Step.drive(...)` takes a path. Pass a command or an auto to the group as it is.");
    const run = new RunReader(node, lowering);
    for (const call of rest) run.read(call);
    run.finish();
    lowering.ranges.set(node, { from: from ?? item.line, to: item.endLine });
    return { node, from };
  }
  refuseClosestSpotStep(expr, lang);
  const inline = inlineTo(expr);
  if (inline != null) {
    const node = toStepOf(inline, "`Tempo.to(...)`", lowering);
    lowering.ranges.set(node, { from: item.line, to: item.endLine });
    return { node, from: item.line };
  }
  if (expr.kind === "name" && !expr.name.includes(".") && !expr.name.includes("::")) {
    const name = expr.name;
    const intermediate = lowering.intermediates.get(name);
    if (intermediate != null) return { node: lowerIntermediate(intermediate, lowering), from: null };
    const span = { from: item.declarations.get(name) ?? item.line, to: item.endLine };
    const leaf = (node: Draft): { node: Draft; from: number } => { lowering.ranges.set(node, span); return { node, from: span.from }; };
    const pathId = symbols.paths.get(name);
    if (pathId != null) return leaf({ kind: "composer", id: "", composerId: pathId });
    const autoId = symbols.autos.get(name);
    if (autoId != null) return leaf({ kind: "setlist", id: "", setlistId: autoId });
    const commandId = symbols.commands.get(name);
    if (commandId != null) return leaf({ kind: "command", id: "", commandId });
    // C++ passes a step's command as the local a factory call fills, which std::move reads below.
    const code = lang === "cpp" ? null : codeOnlyStep(name, lowering);
    if (code) return leaf(code);
    throw nothingNamed(expr.line, name, lowering);
  }
  // a Java or Python command method: `intake()` is the command whose code name is that call.
  if (lang !== "cpp" && expr.kind === "chain" && expr.receiver == null && expr.head == null
    && expr.calls.length === 1 && expr.calls[0].args.length === 0) {
    const call = `${expr.calls[0].name}()`;
    const commandId = symbols.commands.get(call);
    const code = commandId == null ? codeOnlyStep(call, lowering) : null;
    if (commandId == null && code == null) throw nothingNamed(expr.line, call, lowering);
    const span = { from: item.line, to: item.endLine };
    const node: Draft = code ?? { kind: "command", id: "", commandId: commandId! };
    lowering.ranges.set(node, span);
    return { node, from: span.from };
  }
  if (lang === "cpp" && expr.kind === "chain" && expr.receiver === "std" && expr.calls.length === 1 && canonicalMethod(expr.calls[0].name) === "move") {
    const call = expr.calls[0];
    expectArity(call, 1, "std::move");
    const target = call.args[0];
    if (target.kind !== "name") throw new CodeError(target.line, `std::move takes the name of a local declared above, not ${describeExpr(target)}.`);
    const binding = lowering.bindings.get(target.name);
    if (binding == null) throw new CodeError(target.line, `\`${target.name}\` isn't declared above. Declare it with \`auto ${target.name} = ...;\` first.`);
    lowering.used.add(target.name);
    const node = resolveBinding(binding, lowering, true);
    const from = item.declarations.get(target.name) ?? binding.line;
    lowering.ranges.set(node, { from, to: item.endLine });
    return { node, from };
  }
  throw new CodeError(expr.line, `Expected the name of a path, auto or command here, not ${describeExpr(expr)}.`);
}

/** refuse a `Step.driveToClosest(...)` group member or Check side: Tempo has no closest spot drive. */
function refuseClosestSpotStep(expr: Expr, lang: CodeLang): void {
  const closest = stepDrive(expr, "driveToClosest");
  if (closest == null) return;
  const call = closest.calls[0];
  throw closestSpotRemoved(call.line, `${closest.receiver}${lang === "cpp" ? "::" : "."}${call.name}`, DRIVE_A_PATH);
}

/**
 * a command factory call resolves to the command whose C++ code name it calls.
 * A step's (`codeOnly`) may call a factory Library does not have, kept as code only.
 */
function resolveBinding(binding: Binding, lowering: Lowering, codeOnly = false): Extract<Draft, { kind: "command" }> {
  const expr = binding.expr;
  if (expr.kind === "chain" && expr.calls.length === 1) {
    const call = expr.calls[0];
    if (expr.receiver == null && call.args.length === 0) {
      const commandId = lowering.symbols.commands.get(call.name);
      const code = commandId == null && codeOnly ? codeOnlyStep(call.name, lowering) : null;
      if (code) return code;
      if (commandId == null) {
        throw unknownName(binding.line, "command factory", "command factories", `${call.name}()`, [...lowering.symbols.commands.keys()].map((name) => `${name}()`));
      }
      return { kind: "command", id: "", commandId };
    }
  }
  throw new CodeError(binding.line, `A local here should be a command factory call like makeIntakeCommand(), not ${describeExpr(expr)}.`);
}

/**
 * the command a run's call passes: a command's code name in Java and Python,
 * in C++ the pointer `owner.get()` borrowed from a local that owns it.
 */
function runCommandArg(expr: Expr, what: string, lowering: Lowering): string {
  const { lang, symbols } = lowering;
  if (lang === "cpp") {
    // a handle robot code owns, or `owner.get()` of a static local that outlives the function.
    // cppCommandHandles gives no two commands one handle, so each reads back to one command.
    const byCommand = cppCommandHandles(Object.values(lowering.ctx.commands.byId), cppSensorNames([...(lowering.ctx.sensors ?? NO_SENSORS).values()]));
    const handles = new Map([...byCommand].map(([commandId, handle]) => [handle, commandId] as const));
    const example = handles.size > 0 ? ` like \`${handles.keys().next().value}\`` : "";
    if (expr.kind === "name" && !lowering.bindings.has(expr.name)) {
      const commandId = handles.get(expr.name);
      if (commandId != null) return commandId;
      throw unknownName(expr.line, "command handle", "command handles", expr.name, [...handles.keys()]);
    }
    const call = expr.kind === "chain" && expr.receiver != null && !expr.receiver.includes("::") && expr.calls.length === 1
      && expr.calls[0].name === "get" && expr.calls[0].args.length === 0 ? expr : null;
    const binding = call ? lowering.bindings.get(call.receiver!) : undefined;
    if (call && binding == null) throw new CodeError(expr.line, `\`${call.receiver}\` isn't declared above.`);
    if (call) lowering.used.add(call.receiver!);
    if (!binding) {
      throw new CodeError(expr.line, `${what} borrows its command: pass the handle robot code owns${example}, not ${describeExpr(expr)}.`);
    }
    const commandId = resolveBinding(binding, lowering).commandId;
    if (!binding.isStatic) {
      const handle = byCommand.get(commandId) ?? "";
      throw new CodeError(expr.line, `\`${call!.receiver}\` ends with the function that builds the auto, and the run uses its command after that. Pass the handle robot code owns, \`${handle}\`.`);
    }
    return commandId;
  }
  const ref = expr.kind === "name" ? expr.name
    : expr.kind === "chain" && expr.receiver == null && expr.head == null && expr.calls.length === 1 && expr.calls[0].args.length === 0
      ? `${expr.calls[0].name}()` : null;
  const commandId = ref == null ? undefined : symbols.commands.get(ref);
  if (commandId != null) return commandId;
  if (ref != null && (symbols.paths.has(ref) || symbols.autos.has(ref))) {
    throw new CodeError(expr.line, `${what} takes a command, and ${ref} is a ${symbols.paths.has(ref) ? "path" : "an auto"}.`);
  }
  throw ref == null
    ? new CodeError(expr.line, `${what} takes a command's code name, not ${describeExpr(expr)}.`)
    : unknownName(expr.line, "command", "commands", ref, [...symbols.commands.keys()]);
}

/** the code name a check passes: a plain name, or in Java the method a `() -> name()` lambda calls. */
function checkRef(expr: Expr, lang: CodeLang): string | null {
  if (lang === "java" && expr.kind === "lambda" && !expr.param && !Array.isArray(expr.body)) {
    const body = expr.body;
    if (body.kind === "chain" && body.receiver == null && body.head == null && body.calls.length === 1 && body.calls[0].args.length === 0) {
      return `${body.calls[0].name}()`;
    }
  }
  return expr.kind === "name" && /^[A-Za-z_][A-Za-z0-9_]*$/.test(expr.name) ? expr.name : null;
}

/** the Sensors entry a check names by its code name. */
function sensorOf(expr: Expr, lowering: Lowering, what: string): string {
  const ref = checkRef(expr, lowering.lang);
  const sensor = ref == null ? undefined : sensorWithCodeName(lowering.ctx.sensors ?? NO_SENSORS, ref, lowering.lang);
  if (sensor) return sensor.id;
  throw new CodeError(expr.line, ref == null
    ? `${what} takes a sensor's code name, not ${describeExpr(expr)}.`
    : `${ref} isn't the code name of a sensor. Add it in Sensors, or use one of theirs.`);
}

/** `Condition.x(...)`, `tempo::Condition::x(...)`: its kind and arguments, or null for anything else. */
function conditionFactory(expr: Expr): { kind: string; args: Expr[]; call: Call } | null {
  const factory = asFactory(expr);
  return factory != null && factory.type === "Condition" ? { kind: factory.method, args: factory.args, call: factory.call } : null;
}

/** a match time's seconds, checked as the bindings check them. */
function matchTimeOf(factory: { args: Expr[]; call: Call }): number {
  expectArity(factory.call, 1, "Condition.matchTime");
  const seconds = asSeconds(factory.args[0], "The match time");
  if (seconds < 0) throw new CodeError(factory.call.line, `Match time must be finite and non-negative; got ${r(seconds)}.`);
  return seconds;
}

/** what a `.when(...)` checks: a sensor's supplier, `Condition.when(sensor)`, or `Condition.matchTime(t)`. */
function checkConditionOf(expr: Expr, lowering: Lowering): CheckCondition {
  const factory = conditionFactory(expr);
  if (factory == null) return { kind: "sensor", sensorId: sensorOf(expr, lowering, "`.when(...)`") };
  if (factory.kind === "matchTime") return { kind: "matchTime", seconds: matchTimeOf(factory) };
  if (factory.kind === "when") {
    expectArity(factory.call, 1, "Condition.when");
    return { kind: "sensor", sensorId: sensorOf(factory.args[0], lowering, "`Condition.when(...)`") };
  }
  // a check made once, off any path, has no robot position to read.
  if (LEG_CONDITIONS.has(factory.kind) || ["always", "inside", "near"].includes(factory.kind)) {
    throw new CodeError(factory.call.line, SETLIST_REFUSALS.whenCondition(factory.kind));
  }
  throw new CodeError(factory.call.line, `Condition.${factory.call.name}(...) isn't a condition the editor reads.`);
}

/**
 * the commands written after one `drive(path)` or `Step.drive(path)`, read as
 * the bindings take them: whole run first, then each `.at(n)` scoping the
 * commands after it.
 */
class RunReader {
  private readonly commands: RunCommand[] = [];
  private leg: string | undefined;
  private readonly path: RunPath | undefined;

  constructor(private readonly node: RunStep, private readonly lowering: Lowering) {
    this.path = runPath(node, lowering.ctx.paths);
  }

  read(call: Call): void {
    const name = canonicalMethod(call.name);
    const one = () => { expectArity(call, 1, `.${call.name}`); return call.args[0]; };
    switch (name) {
      case "at": return this.enterLeg(call, one());
      case "leg": throw renamedCall(call.line, call.name, "at", ".at(2)");
      case "required": case "runAt": case "runDuring": throw retiredRunCall(call.line, call.name);
      case "run": {
        if (call.args.length === 4) throw windowTakesOneCommand(call);
        expectArity(call, [2, 3], ".run");
        if (call.args.length === 3) {
          const from = expectNumber(call.args[0], "The window start"), to = expectNumber(call.args[1], "The window end");
          if (!(0 <= from && from <= to && to <= 1)) throw new CodeError(call.line, "A run window must satisfy 0 <= from <= to <= 1.");
          this.add("during", { commandId: runCommandArg(call.args[2], ".run", this.lowering),
            ...(from === 0 ? {} : { from }), ...(to === 1 ? {} : { to }) }, call.line);
        } else {
          const at = call.args[0].kind === "number" ? { kind: "progress" as const, fraction: expectNumber(call.args[0], "The progress fraction") } : this.runCondition(call.args[0]);
          if (at.kind === "progress" && (at.fraction < 0 || at.fraction > 1)) throw new CodeError(call.line, "A run fraction must be in [0, 1].");
          this.add("at", { commandId: runCommandArg(call.args[1], ".run", this.lowering), at }, call.line);
        }
        return;
      }
      case "endWhen": {
        const expr = one();
        const ref = checkRef(expr, this.lowering.lang);
        if (ref == null) throw new CodeError(expr.line, `\`.${call.name}(...)\` takes a sensor's code name or a condition's, not ${describeExpr(expr)}.`);
        const sensor = sensorWithCodeName(this.lowering.ctx.sensors ?? NO_SENSORS, ref, this.lowering.lang);
        if (!sensor && ref.length > MAX_SETLIST_STRING_LENGTH) {
          throw new CodeError(expr.line, `An end-when name can be ${MAX_SETLIST_STRING_LENGTH} characters long. Shorten ${ref.slice(0, 24)}...`);
        }
        this.add("endWhen", sensor ? { untilSensor: sensor.id } : { until: ref }, call.line);
        return;
      }
      case "giveUpAfter": {
        const seconds = asSeconds(one(), "The give-up time");
        if (!(seconds > 0)) throw new CodeError(call.line, SETLIST_REFUSALS.giveUp);
        this.add("giveUpAfter", { seconds }, call.line);
        return;
      }
      case "runBefore":
      case "runAfter":
      case "runOnFailure":
        this.add(RUN_PHASE_OF[name], { commandId: runCommandArg(one(), `\`.${call.name}(...)\``, this.lowering) }, call.line);
        return;
      default:
        throw new CodeError(call.line, `The editor doesn't understand \`.${call.name}(\` after a drive. It knows: ${RUN_CALLS[this.lowering.lang].map((entry) => `.${entry}`).join(", ")}.`);
    }
  }

  private enterLeg(call: Call, expr: Expr): void {
    const n = expectNumber(expr, "The waypoint number");
    if (!Number.isInteger(n)) throw new CodeError(call.line, `.at(n) takes a whole waypoint number; got ${r(n)}.`);
    if (n < 1) throw new CodeError(call.line, SETLIST_REFUSALS.atFromOne(n));
    const path = this.path;
    const legs = Math.max(0, (path?.waypoints.length ?? 0) - 1);
    if (!path || n > legs) {
      const route = this.node.kind === "to" ? "the route from the robot's pose" : path?.name ?? "this path";
      throw new CodeError(call.line, `.at(${n}) is not a waypoint of ${route}, which has ${legs} waypoint${legs === 1 ? "" : "s"}.`);
    }
    this.leg = this.node.kind === "to" ? TO_LEG_ID : this.waypointId(this.lowering.ctx.paths[this.node.composerId], n);
  }

  /** the id of waypoint `n` of `path`, giving the path's waypoints ids when they have none. */
  private waypointId(path: PathProject, n: number): string {
    const minted = this.lowering.pathWaypoints.get(path.id);
    const waypoints = minted ?? path.waypoints;
    if (waypoints[n].id != null) return waypoints[n].id!;
    const withIds = waypoints.map((waypoint) => waypoint.id != null ? waypoint : { ...waypoint, id: uid("wp") });
    this.lowering.pathWaypoints.set(path.id, withIds);
    return withIds[n].id!;
  }

  private runCondition(expr: Expr): RunCondition {
    const factory = conditionFactory(expr);
    if (factory == null) throw new CodeError(expr.line, `\`.run(...)\` starts with a path fraction or a Condition, like Condition.progress(0.5), not ${describeExpr(expr)}.`);
    if (factory.kind === "always") throw new CodeError(factory.call.line, SETLIST_REFUSALS.always);
    if (factory.kind !== "progress" && LEG_CONDITIONS.has(factory.kind) && this.leg == null) throw new CodeError(factory.call.line, SETLIST_REFUSALS.legOnlyCondition(factory.kind));
    switch (factory.kind) {
      case "progress": {
        expectArity(factory.call, 1, "Condition.progress");
        const fraction = expectNumber(factory.args[0], "The progress fraction");
        if (fraction < 0 || fraction > 1) throw new CodeError(factory.call.line, `Progress must be a fraction in [0, 1]; got ${r(fraction)}.`);
        return { kind: "progress", fraction };
      }
      case "matchTime": return { kind: "matchTime", seconds: matchTimeOf(factory) };
      case "when":
        expectArity(factory.call, 1, "Condition.when");
        return { kind: "sensor", sensorId: sensorOf(factory.args[0], this.lowering, "`Condition.when(...)`") };
      default:
        throw new CodeError(factory.call.line, `The editor reads a run's at commands at a point on the way to a waypoint, a match time or a sensor, not Condition.${factory.call.name}(...).`);
    }
  }

  private add(phase: RunPhase, fields: Partial<RunCommand>, line: number): RunCommand {
    if (this.commands.length >= MAX_RUN_COMMANDS) {
      throw new CodeError(line, `A drive can carry ${MAX_RUN_COMMANDS} commands of its own. Move some to another drive of the path.`);
    }
    const entry: RunCommand = { id: "", ...(this.leg == null ? {} : { leg: this.leg }), phase, ...fields };
    this.commands.push(entry);
    return entry;
  }

  /** the run's commands onto its node; none leaves the node as a plain drive. */
  finish(): void {
    if (this.commands.length > 0) this.node.commands = this.commands;
  }
}

/**
 * a Check's side: a path, a drive with its own commands, a command or another
 * auto, or a Setlist the definition writes above it, whose steps the side runs
 * in order (a sequence group side, as the emitter writes a side of several
 * steps).
 */
function lowerLane(expr: Expr, item: Item, lowering: Lowering): CheckSide {
  const { node, from } = resolveRun(expr, item, lowering);
  const range = { from: from ?? item.line, to: item.endLine };
  if (isLaneNode(node)) {
    lowering.ranges.set(node, range);
    return node;
  }
  const side = node.kind === "group" && node.type === "sequence" ? sideOf(node.children, node.id) : sideOf([node], "");
  lowering.ranges.set(side!, lowering.ranges.get(node) ?? range);
  return side!;
}

function lowerItem(item: Item, lowering: Lowering): Draft {
  const { call } = item;
  const name = canonicalMethod(call.name);
  const surface = STATEMENT_CALLS[lowering.lang];
  switch (name) {
    case "driveToClosest":
      throw closestSpotRemoved(call.line, `.${call.name}`, DRIVE_A_PATH);
    case "run":
      // one argument is a step, which `.then(` runs; more attach to a drive above.
      if (call.args.length === 1) throw renamedCall(call.line, call.name, "then", ".then(...)");
      throw new CodeError(call.line, SETLIST_REFUSALS.noDrive);
    case "drive":
    case "then": {
      expectArity(call, 1, `.${call.name}`);
      refuseClosestSpotStep(call.args[0], lowering.lang);
      if (stepDrive(call.args[0]) != null) {
        throw new CodeError(call.line, name === "drive"
          ? "`.drive(...)` takes a path; write its commands after it, like `.drive(path).run(0, 1, ...)`."
          : `\`.${call.name}(...)\` runs a command or an auto. Drive a path with \`.drive(...)\`.`);
      }
      const { node } = resolveRun(call.args[0], item, lowering);
      // a path is driven; a command or another auto is run.
      if (name === "drive" && node.kind === "command" && node.code) throw nothingNamed(call.line, node.code.text, lowering);
      if (name === "drive" && !isRunStep(node)) {
        throw new CodeError(call.line, `\`.${call.name}(...)\` drives a path. Run a command or an auto with \`.then(...)\`.`);
      }
      if (name === "then" && isRunStep(node)) {
        throw new CodeError(call.line, `\`.${call.name}(...)\` runs a command or an auto. Drive a path with \`.drive(...)\`.`);
      }
      if (lowering.ranges.get(node) == null) lowering.ranges.set(node, { from: item.line, to: item.endLine });
      return node;
    }
    case "to": {
      const node = toStepOf(call, "`.to(...)`", lowering);
      lowering.ranges.set(node, { from: item.line, to: item.endLine });
      return node;
    }
    case "waitSeconds":
      throw renamedCall(call.line, call.name, "wait", waitExample(lowering.lang, lowering.ctx.year));
    case "wait": {
      expectArity(call, 1, `.${call.name}`);
      const seconds = asWaitSeconds(call.args[0], "The wait", lowering.lang, waitExample(lowering.lang, lowering.ctx.year));
      if (seconds < 0) throw new CodeError(call.line, SETLIST_REFUSALS.waitDuration);
      const node: Draft = { kind: "wait", id: "", seconds };
      lowering.ranges.set(node, { from: item.line, to: item.endLine });
      return node;
    }
    case "sequence":
    case "parallel":
    case "race":
    case "deadline": {
      const resolved = call.args.map((arg) => resolveRun(arg, { ...item, line: arg.line, endLine: arg.endLine }, lowering));
      const node: Draft = { kind: "group", id: "", type: name as SetlistGroupType, children: resolved.map((child) => child.node) };
      // A group spans from the first C++ occurrence declared for it to its own line.
      const from = Math.min(item.line, ...resolved.flatMap((child) => (child.from == null ? [] : [child.from])));
      lowering.ranges.set(node, { from, to: item.endLine });
      return node;
    }
    case "when": {
      expectArity(call, 2, `.${call.name}`);
      const condition = checkConditionOf(call.args[0], lowering);
      const yes = lowerLane(call.args[1], item, lowering);
      const node: Draft = { kind: "check", id: "", condition, yes, no: null };
      lowering.ranges.set(node, { from: Math.min(item.line, lowering.ranges.get(yes)?.from ?? item.line), to: item.endLine });
      return node;
    }
    case "otherwise":
      throw new CodeError(call.line, SETLIST_REFUSALS.otherwiseAfterWhen);
    default:
      if (RUN_PHASE_OF[name] != null || name === "at") throw new CodeError(call.line, SETLIST_REFUSALS.noDrive);
      if (name === "leg") throw renamedCall(call.line, call.name, "at", ".at(2)");
      throw new CodeError(call.line, `The editor doesn't understand \`.${call.name}(\` here. It knows: ${surface.map((entry) => `.${entry}`).join(", ")}.`);
  }
}

/**
 * a definition's calls in order: each step, a run's commands onto the drive
 * before them, and `.otherwise` onto the `.when` right before it.
 */
function lowerItems(items: readonly Item[], lowering: Lowering): Draft[] {
  const nodes: Draft[] = [];
  let reader: RunReader | null = null;
  let driven: Draft | null = null;
  let open: Extract<Draft, { kind: "check" }> | null = null;
  const extend = (node: Draft, item: Item) => {
    const range = lowering.ranges.get(node);
    lowering.ranges.set(node, { from: range?.from ?? item.line, to: item.endLine });
  };
  for (const item of items) {
    const name = canonicalMethod(item.call.name);
    if (["runAt", "runDuring", "required"].includes(name)) throw retiredRunCall(item.call.line, item.call.name);
    const step = name === "run" && item.call.args.length === 1;
    if (reader != null && driven != null && !step && (RUN_PHASE_OF[name] != null || name === "at" || name === "leg")) {
      reader.read(item.call);
      extend(driven, item);
      continue;
    }
    reader?.finish();
    reader = null;
    driven = null;
    if (name === "otherwise" && open != null) {
      expectArity(item.call, 1, `.${item.call.name}`);
      open.no = lowerLane(item.call.args[0], item, lowering);
      extend(open, item);
      open = null;
      continue;
    }
    const node = lowerItem(item, lowering);
    nodes.push(node);
    open = node.kind === "check" && name === "when" ? node : null;
    if ((name === "drive" || name === "to") && isRunStep(node)) { reader = new RunReader(node, lowering); driven = node; }
  }
  reader?.finish();
  return nodes;
}

/** an intermediate with one statement is that node; otherwise it flattened a sequence group. */
function lowerIntermediate(definition: Definition, lowering: Lowering): Draft {
  const children = lowerItems(definition.items, lowering);
  if (children.length === 1) return children[0];
  const node: Draft = { kind: "group", id: "", type: "sequence", children };
  lowering.ranges.set(node, { from: definition.line, to: definition.endLine });
  return node;
}

/**
 * the current command each command read from code stands for: the one on the
 * same leg with the same phase and the same command, else the one on the same
 * leg with the same phase in the same order. Code writes the whole run's
 * commands first and each leg's after, so a command's place in the code says
 * nothing about which stored command it is.
 */
function matchCommands(draft: readonly RunCommand[], current: readonly RunCommand[]): (RunCommand | undefined)[] {
  const claimed = new Set<RunCommand>();
  const scope = (entry: RunCommand) => `${entry.leg ?? ""}\u0000${entry.phase}`;
  const matched = draft.map((entry) => {
    const same = current.find((other) => !claimed.has(other) && scope(other) === scope(entry)
      && (other.commandId ?? "") === (entry.commandId ?? ""));
    if (same) claimed.add(same);
    return same;
  });
  return matched.map((same, index) => {
    if (same) return same;
    const next = current.find((other) => !claimed.has(other) && scope(other) === scope(draft[index]));
    if (next) claimed.add(next);
    return next;
  });
}

/**
 * a run's commands with the ids of the current run's commands they stand for
 * (matchCommands), and a typed end-when name kept typed while the code still
 * writes it.
 */
function adoptCommands(draft: readonly RunCommand[], current: readonly RunCommand[] | undefined, lang: CodeLang, sensors: SensorLookup): RunCommand[] {
  const matched = matchCommands(draft, current ?? []);
  return draft.map((entry, index) => {
    const same = matched[index];
    const next: RunCommand = { ...entry, id: same?.id || uid("run") };
    // the current end when wins while the code still writes it: its sensor, or its typed
    // name, which Python and C++ write without a Java method's ().
    if (entry.phase === "endWhen" && same?.phase === "endWhen") {
      const written = entry.untilSensor ? sensors.get(entry.untilSensor)?.codeRefs[lang] : entry.until;
      const kept = same.untilSensor ? sensors.get(same.untilSensor) : undefined;
      if (kept && kept.codeRefs[lang] === written) {
        delete next.until;
        next.untilSensor = kept.id;
      } else if (!same.untilSensor && same.until?.trim() && typedConditionName(same.until, lang) === written) {
        delete next.untilSensor;
        next.until = same.until;
      }
    }
    if (entry.at?.kind === "sensor" && same?.at?.kind === "sensor") {
      next.at = { kind: "sensor", sensorId: sameSensor(entry.at.sensorId, same.at.sensorId, lang, sensors) };
    }
    if (entry.phase === "giveUpAfter" && same?.phase === "giveUpAfter") next.seconds = keepNumber(same.seconds, entry.seconds ?? 0, r);
    if (entry.phase === "during" && same?.phase === "during") {
      for (const key of ["from", "to"] as const) {
        if (entry[key] != null && same[key] != null) next[key] = keepNumber(same[key], entry[key], r);
      }
      // a stored command to run as the window stops is in no call, so it stays with the window's command.
      if (same.onEnd != null && same.commandId === entry.commandId) next.onEnd = same.onEnd;
    }
    if (entry.at?.kind === "progress" && same?.at?.kind === "progress") {
      next.at = { kind: "progress", fraction: keepNumber(same.at.fraction, entry.at.fraction, r) };
    }
    if (entry.at?.kind === "matchTime" && same?.at?.kind === "matchTime") {
      next.at = { kind: "matchTime", seconds: keepNumber(same.at.seconds, entry.at.seconds, r) };
    }
    return next;
  });
}

/** the current sensor when it has the code name the code writes, else the one read from the code. */
function sameSensor(read: string, current: string, lang: CodeLang, sensors: SensorLookup): string {
  const kept = sensors.get(current);
  return kept && kept.codeRefs[lang] === sensors.get(read)?.codeRefs[lang] ? current : read;
}

interface Adoption {
  readonly lines: Record<string, LineRange>;
  /** Library's commands, which a code-only step runs when one names its code. */
  readonly commands: NamedCommandLookup;
  /** per Library command, each current step running it in order: the code it keeps, or null for a pick of the command. */
  readonly codes: Map<string, (CodeOnlyRef | null)[]>;
  readonly ranges: Map<Draft, LineRange>;
  readonly lang: CodeLang;
  readonly sensors: SensorLookup;
}

/** fresh ids for new nodes; existing ids and unexpressed fields from the matching current node. */
function adopt(draft: Draft, current: SetlistNode | null | undefined, adoption: Adoption): SetlistNode {
  const matched = current != null && current.kind === draft.kind ? current : undefined;
  const id = matched?.id ?? uid("node");
  const range = adoption.ranges.get(draft);
  if (range != null) adoption.lines[id] = range;
  switch (draft.kind) {
    case "composer": {
      const node: SetlistNode = { kind: "composer", id, composerId: draft.composerId };
      if (matched?.kind === "composer") {
        if (Object.hasOwn(matched, "extensionMode")) node.extensionMode = matched.extensionMode;
        if (Object.hasOwn(matched, "extension")) node.extension = matched.extension;
      }
      if (draft.commands?.length) {
        node.commands = adoptCommands(draft.commands, matched?.kind === "composer" ? matched.commands : undefined, adoption.lang, adoption.sensors);
      }
      return node;
    }
    case "to": {
      const now = matched?.kind === "to" ? matched : undefined;
      // the stored numbers stand while the code writes them as the emitter rounds them.
      const kept = now && !now.code && !draft.code ? now : undefined;
      const node: ToNode = { kind: "to", id, x: keepNumber(kept?.x, draft.x, meters), y: keepNumber(kept?.y, draft.y, meters) };
      if (draft.headingRad != null) node.headingRad = keepNumber(kept?.headingRad, draft.headingRad, r);
      if (draft.bias) {
        node.bias = { dirRad: keepNumber(kept?.bias?.dirRad, draft.bias.dirRad, r), reachM: keepNumber(kept?.bias?.reachM, draft.bias.reachM, meters) };
      }
      if (draft.poseId) node.poseId = draft.poseId;
      if (draft.code) {
        node.code = draft.code;
        // the point the editor last placed the target at stays under the code.
        if (now) { node.x = now.x; node.y = now.y; }
      }
      if (draft.commands?.length) node.commands = adoptCommands(draft.commands, now?.commands, adoption.lang, adoption.sensors);
      return node;
    }
    case "command": {
      // a step the auto keeps as code only, whose code Library now names, reads back keeping its code: the
      // command's steps pair up with the current ones in order, so an explicit pick of it stays a pick.
      const kept = draft.code ? undefined : adoption.codes.get(draft.commandId)?.shift() ?? undefined;
      const code = draft.code ?? kept;
      const node: SetlistNode = { kind: "command", id, commandId: code ? "" : draft.commandId, ...(code ? { code } : {}) };
      if (matched?.kind === "command" && matched.estDurationS != null) node.estDurationS = matched.estDurationS;
      return node;
    }
    case "wait":
      return { kind: "wait", id, seconds: keepNumber(matched?.kind === "wait" ? matched.seconds : undefined, draft.seconds, r) };
    case "setlist":
      return { kind: "setlist", id, setlistId: draft.setlistId };
    case "check": {
      const now = matched?.kind === "check" ? matched : undefined;
      const condition: CheckCondition = draft.condition.kind === "matchTime" && now?.condition.kind === "matchTime"
        ? { kind: "matchTime", seconds: keepNumber(now.condition.seconds, draft.condition.seconds, r) }
        : draft.condition.kind === "sensor" && now?.condition.kind === "sensor"
          ? { kind: "sensor", sensorId: sameSensor(draft.condition.sensorId, now.condition.sensorId, adoption.lang, adoption.sensors) }
          : draft.condition;
      // a side kept from a newer version stays while the code leaves that side empty.
      const kept = Object.fromEntries(Object.entries(now?.keptSides ?? {}).filter(([lane]) => (lane === "yes" ? draft.yes : draft.no) == null));
      return {
        kind: "check", id, condition,
        yes: draft.yes && adopt(draft.yes, now?.yes, adoption) as CheckSide,
        no: draft.no && adopt(draft.no, now?.no, adoption) as CheckSide,
        ...(Object.keys(kept).length > 0 ? { keptSides: kept } : {}),
      };
    }
    case "group": {
      const currentChildren = matched?.kind === "group" ? matched.children : [];
      return {
        kind: "group", id, type: draft.type,
        children: draft.children.map((child, index) => adopt(child, currentChildren[index], adoption)),
      };
    }
  }
}

/**
 * parses the authored Setlist definitions back into the auto. The last
 * definition is the root; the ones before it are intermediates referenced by
 * name from group calls.
 */
export function parseAutoCode(text: string, lang: CodeLang, ctx: AutoParseContext): AutoParseOutcome {
  text = normalizeFactoryReferences(text, lang, Object.values(ctx.commands.byId).map((command) => command.codeRefs.java),
    [...(ctx.sensors?.values() ?? [])].map((sensor) => sensor.codeRefs.java));
  try {
    const parsed = parseChain(text, lang);
    if (!parsed.ok) throw new CodeError(parsed.line, parsed.message, parsed.unsupported);
    const lookup: AutoCodegenLookup = {
      composer: (id) => ctx.paths[id], setlist: (id) => ctx.autos[id], namedCommands: ctx.commands, sensors: ctx.sensors, poses: ctx.poses,
    };
    const rootSymbol = (document: AutoProject, built?: GenerationResult<AutoSourceUnitIr>): string => {
      const ir = built ?? buildAutoCodegenIr(document, lookup, lang);
      const root = ir.ok ? ir.value.definitions.find((definition) => definition.id === ir.value.rootDefinitionId) : undefined;
      return root?.kind === "setlist" ? root.symbol
        : new SymbolAllocator(autoReservedSymbols(lookup, document, lang), lang).allocate(document.codeName || document.name, "setlist", Boolean(document.codeName));
    };
    const currentIr = buildAutoCodegenIr(ctx.current, lookup, lang);
    const currentSymbol = rootSymbol(ctx.current, currentIr);
    const { definitions, bindings } = readDefinitions(parsed.ast.statements, lang, currentSymbol);
    if (definitions.length === 0) {
      throw new CodeError(0, `Expected a Setlist definition like \`${SETLIST_DEFINITION[lang]}\` here.`);
    }
    // the auto is the last Setlist, named when it registers in the auto chooser and unnamed
    // when it stays out of it; every Setlist before it is a piece of it.
    const root = definitions[definitions.length - 1];
    const codeName = declarationCodeName(root.symbol, ctx.current.codeName, currentSymbol,
      () => rootSymbol({ ...ctx.current, codeName: undefined }), root.line);
    const intermediates = new Map(definitions.slice(0, -1).map((definition) => [definition.symbol, definition] as const));
    const symbols = autoSymbols(ctx, lang, currentIr);
    const lowering: Lowering = { ctx, lang, symbols, intermediates, bindings, used: new Set(), ranges: new Map(), pathWaypoints: new Map() };
    const children = lowerItems(root.items, lowering);
    // a local no step uses has no step to be written with, so the next write would drop it.
    for (const [name, binding] of bindings) {
      if (!lowering.used.has(name)) throw new CodeError(binding.line, `No step uses the local \`${name}\`. Keep code that is not a step's command outside the Setlist.`);
    }
    const lines: Record<string, LineRange> = {};
    const codes = new Map<string, (CodeOnlyRef | null)[]>();
    const library = Object.values(ctx.commands.byId);
    const collect = (node: SetlistNode): void => {
      if (node.kind === "command") {
        const id = stepCommandId(node, library);
        if (id) codes.set(id, [...codes.get(id) ?? [], node.code ?? null]);
      }
      if (node.kind === "group") node.children.forEach(collect);
      if (node.kind === "check") [node.yes, node.no].forEach((side) => { if (side) collect(side); });
    };
    collect(ctx.current.root);
    const adoption: Adoption = { lines, ranges: lowering.ranges, lang, sensors: ctx.sensors ?? NO_SENSORS, commands: ctx.commands, codes };
    const rootNode = adopt({ kind: "group", id: "", type: "sequence", children }, ctx.current.root, adoption) as AutoProject["root"];
    // what the code reads into is stored, so it has to load again.
    const stored = migrateSetlistTree(rootNode);
    if (stored.issues.length > 0) {
      throw new CodeError(root.line, `This code makes an auto Tempo can't save: ${stored.issues[0].message}`);
    }
    const lastLine = text.split("\n").length - 1;
    lines[rootNode.id] = { from: 0, to: lastLine };
    const doc = quantizeDocument({ ...ctx.current, root: rootNode });
    const pathWaypoints = lowering.pathWaypoints.size > 0 ? quantizeDocument(Object.fromEntries(lowering.pathWaypoints)) : undefined;
    if (codeName !== ctx.current.codeName) {
      if (codeName === undefined) delete doc.codeName; else doc.codeName = codeName;
    }
    // the name the root Setlist is made with is the auto's name, as desktop read-back takes it.
    if (root.named && root.name !== ctx.current.name) {
      if (!root.name.trim()) throw new CodeError(root.line, "The auto's name can't be empty. Name it between the quotes.");
      doc.name = root.name;
      // the declaration keeps the name it is written with, which would otherwise follow the auto's new name.
      if (doc.codeName === undefined && rootSymbol(doc) !== root.symbol) doc.codeName = root.symbol;
    }
    if (codeName !== ctx.current.codeName || rootSymbol(doc) !== root.symbol) {
      const generated = generateRoutineSource(doc, lang, lookup, ctx.year, root.named ? {} : { chooser: false });
      if (!generated.ok) throw new CodeError(root.line, generated.issues[0].message);
      const region = generated.value.regions.find((region) => region.kind === "authored")!;
      return { ok: true, doc, ...refreshNamedSource(text, lines, region), ...(pathWaypoints ? { pathWaypoints } : {}) };
    }
    return { ok: true, doc, lines, ...(pathWaypoints ? { pathWaypoints } : {}) };
  } catch (error) {
    if (error instanceof CodeError) return { ok: false, line: error.line, message: error.detail, unsupported: error.unsupported || undefined };
    throw error;
  }
}
