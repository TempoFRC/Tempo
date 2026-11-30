// The one call that connects Tempo to a drivetrain. Robot code owns it: the
// editor shows it to copy, finds it in the robot project and tells whether
// its config argument is the config Tempo generates and what it passes as the
// alliance check. Nothing here writes to the call.
import type { Lang } from "../../planner/types";
import type { RobotConfig } from "../robot/robotStore";
import { CONFIG_NAME } from "../robot/code/robotCodegen";
import type { WpilibYear } from "../../code/wpilibNames";
import { sourceMask } from "../../code/existing";
import type { CodeDestinations } from "./destinations";
import type { ConfigHolder } from "./setupBlock";
import { noteBlockHolder, type TeamFileAt } from "./blockHolders";
import { includePath, placement } from "./where";
import { importsFor } from "../sync/sourceImports";

export { importsFor };

/** How robot code reaches the generated config. */
export interface SetupReference {
  /** the expression that names the config, such as `Constants.CONFIG`. */
  expression: string;
  /** the import or include robot code needs for it; empty when it needs none. */
  imports: string;
  /** matches a config argument, whitespace removed, that is this config. */
  matches: RegExp;
  /** the config has no file yet, so the expression names its constant with no class before it. */
  placeholder?: true;
  /** the C++ include names a header beside the sources by its path in the source folder, since the file the call goes in is not known. */
  fromSources?: true;
}

const escape = (text: string) => text.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

/** Reads the class `source`, the class file `at` names in the code folder, declares for the config block, and stores it in the config's home. */
export function noteConfigHolder(codebaseDir: string, lang: Lang, at: TeamFileAt, source: string): ConfigHolder | null {
  return noteBlockHolder(codebaseDir, lang, at, source, "config");
}

/**
 * How robot code names the config. For a class of the team's, `holder` is
 * the class its file declares; left out, it is the one the config's home
 * stores, and a home that stores none is taken to declare the class the file
 * is named for, in the package its folder spells. A config with no file is
 * named by its member alone.
 */
export function setupReference(lang: Lang, destinations: CodeDestinations, holder?: ConfigHolder | null): SetupReference {
  const setup = placement("setup", lang, destinations);
  // no file yet: the member as it is pasted, which a call in the same class reaches by its bare name.
  if (!setup) {
    const expression = CONFIG_NAME[lang];
    return { expression, imports: "", matches: new RegExp(`(?:^|\\.|::)${escape(expression)}$`), placeholder: true };
  }
  // a class of the team's: the config is a member of the class its file declares (Python: a constant of its module).
  if (setup.connected) {
    const parts = setup.path.replace(/\.[^./]+$/, "").split("/");
    const name = parts.pop()!;
    if (lang === "python") {
      // the call may sit in the same module, where the constant is named bare.
      return { expression: `${name}.CONFIG`, imports: parts.length ? `from ${parts.join(".")} import ${name}` : `import ${name}`,
        matches: new RegExp(`^(?:(?:[\\w.]+\\.)?${escape(name)}\\.)?CONFIG$`) };
    }
    const declared = holder === undefined ? setup.holder ?? null : holder;
    const recorded = setup.className ?? name;
    const include = setup.beside ? { fromSources: true as const } : {};
    if (lang === "java") {
      const { scope, classes } = declared ?? { scope: parts, classes: [recorded] };
      // the outermost class is imported, and a nested class is named through it.
      return { expression: `${classes.join(".")}.CONFIG`, imports: scope.length ? `import ${[...scope, classes[0]].join(".")};` : "",
        matches: new RegExp(`(?:^|\\.)${escape(classes.join("."))}\\.CONFIG$`) };
    }
    const { scope, classes } = declared ?? { scope: [], classes: [recorded] };
    // code inside the class's namespace may leave the namespace out.
    return { expression: `${[...scope, ...classes].join("::")}::kConfig`, imports: `#include "${includePath(setup)}"`,
      matches: new RegExp(`(?:^|::)${escape(classes.join("::"))}::kConfig$`), ...include };
  }
  if (lang === "java") {
    return { expression: `${setup.className}.CONFIG`, imports: setup.packageName ? `import ${setup.packageName}.${setup.className};` : "",
      matches: new RegExp(`(?:^|\\.)${escape(setup.className!)}\\.CONFIG$`) };
  }
  if (lang === "python") {
    const parts = setup.path.replace(/\.py$/, "").split("/");
    const module = parts.pop()!;
    return { expression: `${module}.CONFIG`, imports: parts.length ? `from ${parts.join(".")} import ${module}` : `import ${module}`,
      matches: new RegExp(`(?:^|\\.)${escape(module)}\\.CONFIG$`) };
  }
  const qualified = [...setup.packageName!.split(".").filter(Boolean), setup.className].join("::");
  return { expression: `${qualified}::kConfig`, imports: `#include "${includePath(setup)}"`,
    matches: new RegExp(`(?:^|::)${escape(setup.className!)}::kConfig$`), ...(setup.beside ? { fromSources: true as const } : {}) };
}

/** What the fifth argument is while the config has no file: the one comment line above such a call. */
export const placeholderNote = (lang: Lang) => `${CONFIG_NAME[lang]} is in the Robot config code.`;

/** What the include of a config header beside the sources is relative to: the one comment line above such a call. */
export const INCLUDE_NOTE = "The #include path is relative to src/main/cpp.";

export interface ConfigureSnippet {
  imports: string; call: string; text: string;
  /** the include names a header beside the sources by its path in the source folder (`INCLUDE_NOTE`). */
  fromSources?: true;
  /** the config has no file, and the call names it by its bare member. */
  placeholder?: true;
}

/** The team's alliance check as code can carry it: what the call passes and the imports it needs. */
export interface AllianceCheck { code: string; imports: readonly string[] }

/** why the robot code given as the alliance check can't go in a `lang` call, or null. */
export function isRedAllianceIssue(cfg: Pick<RobotConfig, "isRedAlliance" | "isRedAllianceWithheld">, lang: Lang): string | null {
  if (cfg.isRedAllianceWithheld) return "Is red alliance was left out of this workspace. Read the robot project back or enter it again.";
  const open = "([{", close = ")]}", stack: string[] = [];
  const code = sourceMask(cfg.isRedAlliance ?? "", lang).code;
  // the code is one argument of the call: a comma or semicolon outside its brackets would end it.
  let separated = false;
  for (const ch of code) {
    if (open.includes(ch)) stack.push(ch);
    else if (close.includes(ch) && stack.pop() !== open[close.indexOf(ch)]) return "Is red alliance has unmatched brackets.";
    else if ((ch === "," || ch === ";") && !stack.length) separated = true;
  }
  if (stack.length) return "Is red alliance has unmatched brackets.";
  return separated || (cfg.isRedAlliance?.trim() && !code.trim()) ? "Is red alliance must be one expression." : null;
}

/** The check the call to copy carries, with the kept imports its names use; none while the field is empty or its code can't go in a call. */
export function allianceCheck(cfg: Pick<RobotConfig, "isRedAlliance" | "isRedAllianceImports" | "isRedAllianceWithheld">, lang: Lang): AllianceCheck | undefined {
  const code = cfg.isRedAlliance?.trim();
  if (!code || isRedAllianceIssue(cfg, lang)) return undefined;
  return { code, imports: importsFor(code, (cfg.isRedAllianceImports ?? []).join("\n"), lang) };
}

/** whether `code` ends inside a line comment, which would take a comma or parenthesis after it: a character written after the code is masked only there. */
const endsInLineComment = (code: string, lang: Lang) => sourceMask(`${code}x`, lang).code.endsWith(" ");

/** The check's lines in the copied call, indented, with its comma kept out of a trailing comment. */
function snippetCheck(check: AllianceCheck | undefined, lang: Lang): string[] {
  if (!check) return [];
  const code = `    ${check.code.split("\n").join("\n    ")}`;
  return endsInLineComment(check.code, lang) ? [code, "    ,"] : [`${code},`];
}

/**
 * The call a team adds to its robot code, with conventional method names
 * to edit: the pose, the pose reset, the measured robot-relative speeds and
 * the robot-relative drive, then the generated config, the alliance check when
 * there is one, and the subsystem. `setup` names the config another way than
 * the destinations do, as a call in the config's own class does.
 */
export function configureSnippet(lang: Lang, year: WpilibYear, destinations: CodeDestinations,
  setup: SetupReference = setupReference(lang, destinations), check?: AllianceCheck): ConfigureSnippet {
  let imports: string[], lines: string[];
  const alliance = snippetCheck(check, lang);
  if (lang === "java") {
    imports = ["import com.tempo.Tempo;", setup.imports];
    lines = ["Tempo.configure(", "    this::getPose,", "    this::resetPose,", "    this::getRobotRelativeSpeeds,", "    this::driveRobotRelative,",
      `    ${setup.expression},`, ...alliance, "    this);"];
  } else if (lang === "python") {
    imports = ["from tempo import Tempo", setup.imports];
    lines = ["Tempo.configure(", "    self.get_pose,", "    self.reset_pose,", "    self.get_robot_relative_speeds,", "    self.drive_robot_relative,",
      `    ${setup.expression},`, ...alliance, "    self)"];
  } else {
    const [pose, speeds] = year === "2027" ? ["wpi::math::Pose2d", "wpi::math::ChassisVelocities"] : ["frc::Pose2d", "frc::ChassisSpeeds"];
    imports = ["#include <tempo/wpi/Setlist.h>", setup.imports];
    lines = ["tempo::wpi::configure(", "    [this] { return GetPose(); },", `    [this](const ${pose}& pose) { ResetPose(pose); },`,
      "    [this] { return GetRobotRelativeSpeeds(); },", `    [this](const ${speeds}& speeds) { DriveRobotRelative(speeds); },`,
      `    ${setup.expression},`, ...alliance, "    {this});"];
  }
  const header = [...new Set([...imports, ...check?.imports ?? []].filter(Boolean))].join("\n");
  const mark = lang === "python" ? "#" : "//";
  const call = [...(setup.placeholder ? [`${mark} ${placeholderNote(lang)}`] : []),
    ...(setup.fromSources ? [`${mark} ${INCLUDE_NOTE}`] : []), ...lines].join("\n");
  return { imports: header, call, text: `${header}\n\n${call}\n`, ...(setup.placeholder ? { placeholder: true as const } : {}),
    ...(setup.fromSources ? { fromSources: true as const } : {}) };
}

/** What a configure call passes as its config. */
export type ConfigArgument =
  /** the generated setup file's config. */
  | { kind: "gui" }
  /** a `TempoConfig` built in the call. */
  | { kind: "inline" }
  /** anything else, as written. */
  | { kind: "other"; written: string };

/** What a configure call holds where the alliance check goes. */
export type AllianceSlot =
  /** no check: the argument after the config is the subsystem, or there is none. */
  | { kind: "none" }
  /** a check, as written. */
  | { kind: "check"; code: string }
  /** an argument that can't be told from a subsystem. */
  | { kind: "unclear"; written: string };

interface Span { start: number; end: number }

export interface ConfigureCall {
  /** 1-based line of the call. */
  line: number;
  /** offsets of the whole statement, and of the config argument in it. */
  start: number;
  end: number;
  argument: Span;
  config: ConfigArgument;
  alliance: AllianceSlot;
}

const CALL: Record<Lang, RegExp> = {
  java: /\bTempo\s*\.\s*configure\s*\(/g,
  python: /\bTempo\s*\.\s*configure\s*\(/g,
  cpp: /\btempo\s*::\s*wpi\s*::\s*configure\s*\(/g,
};

/**
 * The offset of the `>` closing a type argument list opened at `at`, or -1 for
 * a less-than. A list follows a name or a `.` and holds only type syntax, and
 * a call, brace, name or separator comes after it.
 */
function typeArgumentsEnd(code: string, at: number): number {
  if (!/(?:[A-Za-z_$][\w$]*|\.)\s*$/.test(code.slice(Math.max(0, at - 80), at))) return -1;
  let depth = 0;
  for (let offset = at; offset < code.length; offset++) {
    const ch = code[offset];
    if (ch === "<") depth++;
    else if (ch === ">" && --depth === 0) return /^\s*(?:[({,):.>]|[A-Za-z_$])/.test(code.slice(offset + 1)) ? offset : -1;
    else if (!/[\w$\s,.?&*:[\]()]/.test(ch)) return -1;
  }
  return -1;
}

/** the top-level arguments of the call opened at `open`, and the offset after its closing parenthesis. */
function callArguments(code: string, open: number): { spans: Span[]; close: number } | null {
  const spans: Span[] = [];
  let depth = 0, start = open + 1;
  for (let offset = open + 1; offset < code.length; offset++) {
    const ch = code[offset];
    if (ch === "<") {
      // a comma between type arguments separates no call arguments.
      const end = typeArgumentsEnd(code, offset);
      if (end > 0) offset = end;
    } else if ("([{".includes(ch)) depth++;
    else if (")]}".includes(ch)) {
      if (depth-- === 0) {
        if (code.slice(start, offset).trim() || spans.length) spans.push({ start, end: offset });
        return { spans, close: offset + 1 };
      }
    } else if (ch === "," && depth === 0) { spans.push({ start, end: offset }); start = offset + 1; }
  }
  return null;
}

const trimmed = (source: string, span: Span) => {
  const text = source.slice(span.start, span.end);
  const lead = text.length - text.trimStart().length;
  return { start: span.start + lead, end: span.start + text.trimEnd().length };
};

/** `code` with the indent its lines after the first share removed. */
function dedented(code: string): string {
  const [first, ...rest] = code.split("\n");
  const indent = (line: string) => /^[\t ]*/.exec(line)![0].length;
  const shared = Math.min(...rest.filter((line) => line.trim()).map(indent), Number.MAX_SAFE_INTEGER);
  return [first, ...rest.map((line) => line.slice(Math.min(shared, indent(line))))].join("\n");
}

type Position = "check" | "subsystem" | "unclear";

/** Words that can stand before a name without declaring it. */
const NOT_TYPES = new Set(["return", "new", "throw", "else", "case", "in", "instanceof", "yield", "await", "delete", "goto", "co_return", "co_yield", "using"]);

/** The type a Java or C++ declaration in masked `code` gives `name`, or null. */
function declaredType(code: string, name: string): string | null {
  const pattern = new RegExp(`([A-Za-z_$][\\w$.:]*(?:\\s*<[^;={}]*>)?)[\\s*&]+${escape(name)}\\s*(?=[;=,){(])`, "g");
  for (const match of code.matchAll(pattern)) if (!NOT_TYPES.has(match[1])) return match[1];
  return null;
}

function javaPosition(bare: string, code: string): Position {
  if (/->|::/.test(bare) || /^\(\s*(?:java\.util\.function\.)?BooleanSupplier\s*\)/.test(bare)) return "check";
  // an anonymous class of a boolean supplier is a check like a lambda.
  if (/^new\s+(?:java\s*\.\s*util\s*\.\s*function\s*\.\s*)?(?:BooleanSupplier\b|Supplier\s*<\s*Boolean\s*>)/.test(bare)) return "check";
  if (/^(?:this|super)$/.test(bare) || /^new\b/.test(bare)) return "subsystem";
  const name = /^(?:this\s*\.\s*)?([A-Za-z_$][\w$]*)$/.exec(bare)?.[1];
  const type = name && declaredType(code, name);
  if (!type) return "unclear";
  return /(?:^|\.)BooleanSupplier$|(?:^|\.)Supplier\s*<\s*Boolean\s*>$/.test(type) ? "check" : "subsystem";
}

/** Python states no types, so a name is read by what the file binds it to: a function is a check, a constructed object a subsystem. */
function pythonPosition(bare: string, code: string): Position {
  if (/^lambda\b/.test(bare)) return "check";
  if (bare === "self") return "subsystem";
  if (!/^[A-Za-z_]\w*(?:\s*\.\s*[A-Za-z_]\w*)*$/.test(bare)) return "unclear";
  const parts = bare.split(".").map((part) => part.trim());
  const name = escape(parts.at(-1)!);
  const callable = new RegExp(`\\bdef\\s+${name}\\s*\\(|\\b${name}\\s*(?::[^=\\n]+)?=\\s*lambda\\b`).test(code);
  // a value assigned to the name, or a parameter annotated with a type other than a callable.
  const assigned = new RegExp(`\\b${name}\\s*(?::[^=\\n]+)?=(?!=)\\s*(?!lambda\\b)[A-Za-z_(]|[(,]\\s*${name}\\s*:\\s*(?!(?:typing\\.)?Callable\\b)[A-Za-z_]`).test(code);
  if (callable !== assigned) return callable ? "check" : "subsystem";
  // a method named through its class, such as `AllianceFlipUtil.should_flip`.
  return !callable && parts.length > 1 && /^[A-Z]/.test(parts[0]) ? "check" : "unclear";
}

function cppPosition(bare: string, code: string): Position {
  if (/^\{/.test(bare) || bare === "this") return "subsystem";
  if (/^\[/.test(bare) || /^&?\s*[A-Za-z_]\w*(?:\s*::\s*[A-Za-z_]\w*)+$/.test(bare)) return "check";
  if (/^&\s*[\w.>-]+$/.test(bare)) return "subsystem";
  const name = /^[A-Za-z_]\w*$/.exec(bare)?.[0];
  const type = name && declaredType(code, name);
  if (!type) return "unclear";
  return /^bool$|function\s*<\s*bool\s*\(\s*\)\s*>$/.test(type) ? "check" : "subsystem";
}

const POSITION: Record<Lang, (bare: string, code: string) => Position> = { java: javaPosition, python: pythonPosition, cpp: cppPosition };

/** What the call holds after its config: the check, a subsystem, both or neither. */
function allianceSlot(text: string, code: string, lang: Lang, args: readonly Span[]): AllianceSlot {
  const first = args.length <= 2 ? 1 : 5;
  const rest = args.slice(first);
  if (!rest.length) return { kind: "none" };
  const written = (span: Span) => text.slice(span.start, span.end).trim().replace(/\s+/g, " ");
  const unclear = (span: Span): AllianceSlot => ({ kind: "unclear", written: written(span) });
  if (rest.length > 2 || first === 1 && rest.length > 1) return unclear(rest[0]);
  // the value runs from its first code to the end of the argument, so a comment after it stays with it.
  const check = (span: Span, name = 0): AllianceSlot => {
    const from = span.start + name;
    const inner = code.slice(from, span.end);
    const start = from + inner.length - inner.trimStart().length;
    return { kind: "check", code: dedented(text.slice(start, from + text.slice(from, span.end).trimEnd().length)) };
  };
  const keyword = (span: Span) => lang === "python" ? /^\s*([A-Za-z_]\w*)\s*=(?!=)\s*/.exec(code.slice(span.start, span.end)) : null;
  const keys = rest.map(keyword);
  const named = keys.findIndex((key) => key?.[1] === "is_red_alliance");
  if (named >= 0) return check(rest[named], keys[named]![0].length);
  if (keys.some((key) => key && key[1] !== "drive_subsystem")) return unclear(rest[0]);
  if (keys[0]) return rest.length === 1 ? { kind: "none" } : unclear(rest[0]);
  const position = POSITION[lang](code.slice(rest[0].start, rest[0].end).trim(), code);
  // the config-only form has no subsystem, and a check always comes before one.
  if (position === "check") return check(rest[0]);
  return position === "subsystem" && first === 5 && rest.length === 1 ? { kind: "none" } : unclear(rest[0]);
}

/**
 * Every call in `source` that configures Tempo, in file order: the form that
 * wires a drivetrain, whose config is the fifth argument, and the form that
 * only installs a config, alone or with an alliance check. The four drivetrain
 * arguments are not looked at, so method references, lambdas and getters on
 * other objects all pass.
 */
export function configureCalls(source: string, lang: Lang, setup: SetupReference): ConfigureCall[] {
  const text = source.replace(/\r\n?/g, "\n");
  const code = sourceMask(text, lang).code;
  const found: ConfigureCall[] = [];
  for (const match of code.matchAll(CALL[lang])) {
    const call = callArguments(code, match.index + match[0].length - 1);
    if (!call) continue;
    const trailingComma = call.spans.length > 1 && !code.slice(call.spans.at(-1)!.start, call.spans.at(-1)!.end).trim();
    const args = trailingComma ? call.spans.slice(0, -1) : call.spans;
    // C++ spells the config-only form on another name.
    if (args.length !== 1 && args.length < 5 && !(args.length === 2 && lang !== "cpp")) continue;
    const argument = trimmed(text, args[args.length <= 2 ? 0 : 4]);
    const written = text.slice(argument.start, argument.end);
    const bare = code.slice(argument.start, argument.end).replace(/\s/g, "");
    const config: ConfigArgument = setup.matches.test(bare) ? { kind: "gui" }
      : /^(?:new)?(?:::)?(?:tempo::)?TempoConfig(?:\(\)|\{\})/.test(bare) ? { kind: "inline" } : { kind: "other", written: written.replace(/\s+/g, " ") };
    const end = call.close + (/^[ \t]*;/.exec(code.slice(call.close))?.[0].length ?? 0);
    found.push({ line: text.slice(0, match.index).split("\n").length, start: match.index, end, argument, config,
      alliance: allianceSlot(text, code, lang, args) });
  }
  return found;
}

/**
 * The lines of a config imports block that the alliance check a call in
 * `source` passes needs. A write regenerates the block around them, and the
 * call keeps naming what they import.
 */
export function heldCheckImports(source: string, block: string, lang: Lang): string[] {
  const anyConfig: SetupReference = { expression: "", imports: "", matches: /$^/ };
  return configureCalls(source, lang, anyConfig).flatMap((call) => call.alliance.kind === "check" ? importsFor(call.alliance.code, block, lang) : []);
}

/**
 * The file's one configure call with its config argument replaced by the
 * generated setup's config, as a statement with no indent. Null unless the
 * file holds exactly one such call.
 */
export function callWithSetup(source: string, lang: Lang, setup: SetupReference): string | null {
  const text = source.replace(/\r\n?/g, "\n");
  const calls = configureCalls(text, lang, setup);
  if (calls.length !== 1) return null;
  const [call] = calls;
  const statement = text.slice(call.start, call.argument.start) + setup.expression + text.slice(call.argument.end, call.end);
  const lineStart = text.lastIndexOf("\n", call.start - 1) + 1;
  const indent = /^[ \t]*/.exec(text.slice(lineStart, call.start))![0];
  return statement.split("\n").map((line, index) => index && line.startsWith(indent) ? line.slice(indent.length) : line).join("\n");
}
