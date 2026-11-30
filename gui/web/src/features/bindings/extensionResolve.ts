import type { RobotExtensionSpec, Waypoint } from "../paths/pathEditorStore";
import { codeReferenceName, isCodeCall, type NamedCommand, type NamedRobotExtension } from "../robot/robotStore";
import { commandAlias, cppCommandHandles, cppSensorNames, type NamedSensor } from "./cppNames";

export interface ResolvedEffect {
  kind: "set" | "clear" | "transient";
  /** extension to apply (set/transient); null for clear. */
  ext: RobotExtensionSpec | null;
}
export type EffectMap = Map<string, ResolvedEffect>;

/** preset names are resolved from the stored directional dimensions. */
export function matchingExtension(value: RobotExtensionSpec | null | undefined, extensions: readonly NamedRobotExtension[]): NamedRobotExtension | undefined {
  return value ? extensions.find(({ extension }) => value.frontM === extension.frontM && value.backM === extension.backM
    && value.leftM === extension.leftM && value.rightM === extension.rightM) : undefined;
}

/** per-direction max of two extensions; null means "no extension" (base footprint). */
export function unionMax(
  a: RobotExtensionSpec | null,
  b: RobotExtensionSpec | null,
): RobotExtensionSpec | null {
  if (!a) return b;
  if (!b) return a;
  return {
    frontM: Math.max(a.frontM, b.frontM),
    backM: Math.max(a.backM, b.backM),
    leftM: Math.max(a.leftM, b.leftM),
    rightM: Math.max(a.rightM, b.rightM),
  };
}

/** by language, the names robot code declares for commands and sensors that a generated variable must not take. */
export type DeclaredNames = Readonly<Record<"java" | "python" | "cpp", readonly string[]>>;

/** a C++ name robot code declares: a command's handle or factory, or a sensor's name, with the label of what owns it. */
export interface CppDeclaration {
  readonly kind: "handle" | "factory" | "sensor";
  readonly label: string;
}

/** what robot code names, as the path emitter and its checks read it (buildCommandCallMap). */
export interface BindingNames {
  /** every command's alias: a hook with one of these runs that command. */
  readonly aliases: ReadonlySet<string>;
  /** the names a path's variable avoids, by language (declaredNames). */
  readonly declared: DeclaredNames;
  /** every C++ handle, factory and sensor name, and what owns it. */
  readonly cpp: ReadonlyMap<string, CppDeclaration>;
}

/** what a path hook writes for a command, keyed by the alias path events and fail cases use,
 *  in each language where it is not the alias itself: a Java or Python command's code
 *  name, a value or a method call, and a command's C++ name when that differs from the
 *  alias (cppCommandHandles). An empty entry, or an alias the map lacks, writes the alias.
 *  `names` holds what robot code declares for commands and sensors. */
export type CommandCallMap = ReadonlyMap<string, Readonly<{ java: string; python: string; cpp: string }>> & {
  readonly names?: BindingNames;
};
export const NO_COMMAND_CALLS: CommandCallMap = new Map();

type CommandNaming = Pick<NamedCommand, "id" | "name" | "label" | "codeRefs">;

/**
 * the names robot code declares for commands and sensors that a generated variable in each
 * language would redeclare or hide. A Python function and a value share one namespace, so
 * every Python code name counts, a method by its name. A Java field can share a method's
 * name, so only Java values count, not methods. In C++ every factory, a member function,
 * every handle, a member pointer, and every sensor counts.
 */
function declaredNames(commands: readonly CommandNaming[], sensors: readonly NamedSensor[], cpp: ReadonlyMap<string, CppDeclaration>): DeclaredNames {
  const refs = [...commands.flatMap((command) => command.codeRefs ? [command.codeRefs] : []), ...sensors.map((sensor) => sensor.codeRefs)];
  const names = (values: string[]) => values.map((value) => value.trim()).filter(Boolean);
  return {
    java: names(refs.map((ref) => ref.java)).filter((ref) => !isCodeCall(ref)),
    python: names(refs.map((ref) => codeReferenceName(ref.python.trim()))),
    cpp: [...cpp.keys()],
  };
}

/** every C++ name robot code declares for a command or a sensor; a name two of them share keeps its first owner. */
function cppDeclarations(commands: readonly CommandNaming[], sensors: readonly NamedSensor[], handles: ReadonlyMap<string, string>): Map<string, CppDeclaration> {
  const out = new Map<string, CppDeclaration>();
  const add = (name: string, declaration: CppDeclaration) => { if (name && !out.has(name)) out.set(name, declaration); };
  for (const sensor of sensors) add(sensor.codeRefs.cpp.trim(), { kind: "sensor", label: sensor.label });
  for (const command of commands) {
    const label = command.label ?? command.name ?? command.id;
    const handle = handles.get(command.id);
    if (handle) add(handle, { kind: "handle", label });
    add((command.codeRefs?.cpp ?? "").trim(), { kind: "factory", label });
  }
  return out;
}

export function buildCommandCallMap(commands: readonly CommandNaming[], sensors: readonly NamedSensor[] = []): CommandCallMap {
  const handles = cppCommandHandles(commands, cppSensorNames(sensors));
  const cpp = cppDeclarations(commands, sensors, handles);
  const names: BindingNames = { aliases: new Set(commands.map(commandAlias).filter(Boolean)), declared: declaredNames(commands, sensors, cpp), cpp };
  const out = Object.assign(new Map<string, { java: string; python: string; cpp: string }>(), { names });
  // Java and Python write the code name of the first command with the alias: robot code
  // declares that name, and the alias only when the two are the same.
  for (const command of commands) {
    const alias = commandAlias(command);
    const refs = command.codeRefs;
    if (!alias || !refs || out.has(alias)) continue;
    const java = refs.java.trim(), python = refs.python.trim();
    if ([java, python].some((ref) => ref && ref !== alias)) out.set(alias, { java, python, cpp: "" });
  }
  // C++ passes the first command with the alias, by the name its drive commands pass it by too.
  const named = new Set<string>();
  const seen = new Set<string>();
  for (const command of commands) {
    const alias = commandAlias(command);
    if (seen.has(command.id)) continue;
    seen.add(command.id);
    if (!alias || named.has(alias)) continue;
    named.add(alias);
    const handle = handles.get(command.id);
    if (handle != null && handle !== alias) out.set(alias, { ...(out.get(alias) ?? { java: "", python: "" }), cpp: handle });
  }
  return out;
}

/** the call or name a path emits for a command alias in `language`, or undefined when the
 *  alias itself is the code name. */
export function commandCallFor(calls: CommandCallMap, alias: string, language: "java" | "python" | "cpp"): string | undefined {
  return calls.get(alias.trim())?.[language] || undefined;
}

/** path events reference commands by name. */
export function buildEffectMap(
  commands: NamedCommand[],
  extensions: NamedRobotExtension[],
): EffectMap {
  const byId = new Map(extensions.map((e) => [e.id, e.extension]));
  const out: EffectMap = new Map();
  for (const c of commands) {
    const key = (c.name ?? c.label ?? "").trim();
    if (!key) continue;
    const { kind, target } = c.effect;
    if (kind === "none") continue;
    if (kind === "clear") { out.set(key, { kind: "clear", ext: null }); continue; }
    let ext: RobotExtensionSpec | null = null;
    if (target && "ref" in target) ext = byId.get(target.ref) ?? null;
    else if (target && "inline" in target) ext = { ...target.inline };
    out.set(key, { kind, ext });
  }
  return out;
}

/** one extension per segment (index 1..n-1; index 0 is the start, always null), per spec §4.2. */
export function resolveSegmentExtensions(
  waypoints: Waypoint[],
  effects: EffectMap,
): Array<RobotExtensionSpec | null> {
  const out: Array<RobotExtensionSpec | null> = waypoints.map(() => null);
  let sticky: RobotExtensionSpec | null = null;
  for (let i = 1; i < waypoints.length; i++) {
    const w = waypoints[i];
    const mode = w.extensionMode ?? (w.extension ? "custom" : "auto");
    if (mode === "none") { out[i] = null; sticky = null; continue; }
    if (mode === "custom") { out[i] = w.extension ?? null; sticky = w.extension ?? null; continue; }
    // auto: walk this segment's markers
    const events = w.events ?? [];
    const eff = (name: string): ResolvedEffect | undefined => effects.get(name.trim());
    // 1. before-phase sticky writes land before the drive (transient before = no-op).
    for (const e of events) {
      if (e.phase !== "before") continue;
      const r = eff(e.name);
      if (!r) continue;
      if (r.kind === "set") sticky = r.ext;
      else if (r.kind === "clear") sticky = null;
    }
    // 2. planning footprint = sticky plus every during/at/transient set active this segment.
    let plan = sticky;
    for (const e of events) {
      if (e.phase !== "during" && e.phase !== "at") continue;
      const r = eff(e.name);
      if (r && (r.kind === "set" || r.kind === "transient")) plan = unionMax(plan, r.ext);
    }
    out[i] = plan;
    // 3. persist sticky writes in two passes to match library ordering:
    //    first during/at phase (matching Java/C++/Python "pass 1"), then after phase ("pass 2").
    //    transient never persists. Within each pass, last write wins.
    for (const e of events) {
      if (e.phase !== "during" && e.phase !== "at") continue;
      const r = eff(e.name);
      if (!r) continue;
      if (r.kind === "set") sticky = r.ext;
      else if (r.kind === "clear") sticky = null;
    }
    for (const e of events) {
      if (e.phase !== "after") continue;
      const r = eff(e.name);
      if (!r) continue;
      if (r.kind === "set") sticky = r.ext;
      else if (r.kind === "clear") sticky = null;
    }
  }
  return out;
}

/** whether an extension reaches past the bumpers on some side; generated code writes one that does not as RobotExtension.none(). */
export function isExtended(ext: RobotExtensionSpec | null | undefined): ext is RobotExtensionSpec {
  return ext != null && (ext.frontM !== 0 || ext.backM !== 0 || ext.leftM !== 0 || ext.rightM !== 0);
}

/**
 * each leg's extension as generated path code writes it: resolveSegmentExtensions,
 * with an extension of zero on every side read as none, as the code's
 * RobotExtension.none() is. Index 0 is the start and always null. Codegen
 * emits `.extension(...)` from this list, and the footprint the editor plans
 * (runLegExtensions, plannedLegExtensions) starts from the same list, so a
 * leg's written extension is one value in both.
 */
export function legExtensions(waypoints: Waypoint[], effects: EffectMap): Array<RobotExtensionSpec | null> {
  return resolveSegmentExtensions(waypoints, effects).map((ext) => isExtended(ext) ? ext : null);
}

/** a command one run of a path adds, as footprint inference reads it. */
export interface RunEffectCommand {
  /** the command's alias, the name the effect map keys it by. */
  readonly name: string;
  readonly phase: "before" | "during" | "at" | "after";
  /** the leg it covers, counted from 1, or null for the whole run. */
  readonly leg: number | null;
}

/**
 * each leg's footprint for one run of a path that adds the commands `run`, as
 * the Java, Python and C++ libraries plan that run (RunMerge and
 * ExtensionInference). A leg whose written extension (legExtensions) reaches
 * past the bumpers keeps it. Every other leg, a leg set to no extension
 * included, takes what the commands leave, walked leg by leg over the path's
 * own commands and the run's, whatever the legs' written extensions: before
 * commands first, then the union of every during and at command that sets or
 * holds an extension, then during and at writes, then after writes. A leg's
 * own run commands follow the path's on that leg; a whole-run before command
 * runs ahead of leg 1, a whole-run during or at command through every leg,
 * and a whole-run after command after the last leg. With no run commands this
 * is how the libraries plan the path itself (plannedLegExtensions).
 */
export function runLegExtensions(waypoints: Waypoint[], effects: EffectMap,
  run: readonly RunEffectCommand[]): Array<RobotExtensionSpec | null> {
  const written = legExtensions(waypoints, effects);
  const last = waypoints.length - 1;
  const counted = run.filter((command) => effects.has(command.name.trim())
    && (command.leg == null || (command.leg >= 1 && command.leg <= last)));
  if (last < 1) return written;
  const names = (leg: number, phase: RunEffectCommand["phase"]) => counted
    .filter((command) => command.leg === leg && command.phase === phase).map((command) => command.name);
  const whole = (phase: RunEffectCommand["phase"]) => counted
    .filter((command) => command.leg == null && command.phase === phase).map((command) => command.name);
  const eventNames = (leg: number, phase: string) => (waypoints[leg].events ?? [])
    .filter((event) => event.phase === phase).map((event) => event.name);
  const out: Array<RobotExtensionSpec | null> = waypoints.map(() => null);
  let sticky: RobotExtensionSpec | null = null;
  const write = (name: string) => {
    const effect = effects.get(name.trim());
    if (effect?.kind === "set") sticky = effect.ext;
    else if (effect?.kind === "clear") sticky = null;
  };
  for (let leg = 1; leg <= last; leg++) {
    const before = [...(leg === 1 ? whole("before") : []), ...eventNames(leg, "before"), ...names(leg, "before")];
    // a leg's during list, then its timed triggers, as the libraries keep them.
    const during = [...eventNames(leg, "during"), ...names(leg, "during"), ...whole("during"), ...whole("at"),
      ...eventNames(leg, "at"), ...names(leg, "at")];
    const after = [...eventNames(leg, "after"), ...names(leg, "after"), ...(leg === last ? whole("after") : [])];
    before.forEach(write);
    let footprint: RobotExtensionSpec | null = sticky;
    for (const name of during) {
      const effect = effects.get(name.trim());
      if (effect && (effect.kind === "set" || effect.kind === "transient")) footprint = unionMax(footprint, effect.ext);
    }
    out[leg] = written[leg] ?? (isExtended(footprint) ? footprint : null);
    during.forEach(write);
    after.forEach(write);
  }
  return out;
}

/**
 * each leg's footprint as the robot plans the path on its own: its written
 * extension where one reaches past the bumpers, else what its commands leave.
 * A leg set to no extension writes RobotExtension.none(), which the libraries
 * read as no extension of the leg's own, so a command that extends the robot
 * still does there. The previews plan and draw from this list.
 */
export function plannedLegExtensions(waypoints: Waypoint[], effects: EffectMap): Array<RobotExtensionSpec | null> {
  return runLegExtensions(waypoints, effects, []);
}
