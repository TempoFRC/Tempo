// The check every write of the robot config passes before it reaches the disk:
// a save, a first placement, Add to a file and a move in Place. It compares the
// file as it is with the file as the write leaves it. The edited text has to
// read as the values the GUI holds, every byte outside the requested changes
// has to be the original's, and the team's kept lines and imports have to be
// there. A write that fails changes nothing.
import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import { importYears } from "../../code/wpilibYearNames";
import { sourceMask } from "../../code/existing";
import { applySpans, statedPaths, type ChainSnapshot } from "../robot/code/chainEdit";
import { configStatement, javaName, parseStatement } from "../robot/code/chainSyntax";
import { chainSnapshot, heldExactly, spelled, storedPlaces, type ConfigEdit, type RobotPathLimits } from "../robot/code/robotCodegen";
import { fileYears, pythonWpilibName } from "../robot/code/yearSpelling";
import { importedPathLimits, pathLimitsForCode } from "../robot/defaultLimits";
import type { RobotConfig } from "../robot/robotStore";
import { quantize } from "../../units/precision";
import { discoverRobotConfig } from "../sync/configSource";
import { plainBlockNames } from "../sync/sourceImports";
import { blockRegions, blockText } from "./setupBlock";
import { importedNames, importStatements, inConditional, usedBy } from "./setupEdit";

/** A write the check stopped. The file is unchanged and the workspace keeps the edit. */
export class ConfigSaveError extends Error {
  constructor(file: string, what: string) {
    super(`Tempo couldn't save the robot config to ${file}. The file is unchanged and the edit stays in Tempo. Change ${what} in the file by hand.`);
    this.name = "ConfigSaveError";
  }
}

const TOKEN = /__slot_(\d+)__/g;
// an angle written in tenths of a degree lands on its stored 0.0001 rad, which can be further off a small tolerance than the relative margin.
const sameNumber = (key: string, a: number, b: number) => heldExactly(key)
  ? Math.abs(a - b) <= 2e-3 * Math.max(Math.abs(a), Math.abs(b)) || key === "toleranceRad" && quantize(a, 4) === quantize(b, 4)
  : quantize(a, storedPlaces(key)) === quantize(b, storedPlaces(key));

/** The calls whose settings differ between two snapshots, numbers compared by `same`. */
export function differingCalls(want: ChainSnapshot, got: ChainSnapshot, same: (key: string, a: number, b: number) => boolean = sameNumber): string[] {
  const shape = (text: string) => text.replace(TOKEN, "#");
  const slots = (snapshot: ChainSnapshot, text: string) => [...text.matchAll(TOKEN)].map((match) => snapshot.slots[Number(match[1])]);
  return [...new Set([...Object.keys(want.calls), ...Object.keys(got.calls)])].filter((name) => {
    const a = want.calls[name], b = got.calls[name];
    if (a === undefined || b === undefined || shape(a) !== shape(b)) return true;
    const others = slots(got, b);
    return slots(want, a).some((slot, index) => slot.key !== others[index].key || !same(slot.key, slot.value, others[index].value));
  });
}

/** The calls holding a number the GUI changed from `was` that the text in `got` still has at its old value. */
function lostEdits(was: ChainSnapshot, want: ChainSnapshot, got: ChainSnapshot): string[] {
  // a repeated setting holds one number per call, so each is found by its place among those of its key.
  const numbers = (snapshot: ChainSnapshot) => {
    const seen = new Map<string, number>();
    return new Map(snapshot.slots.map((slot) => {
      const place = seen.get(slot.key) ?? 0;
      seen.set(slot.key, place + 1);
      return [`${slot.key}#${place}`, slot.value];
    }));
  };
  const before = numbers(was), after = numbers(got);
  const stored = (key: string, a: number, b: number) => quantize(a, storedPlaces(key)) === quantize(b, storedPlaces(key));
  const seen = new Map<string, number>();
  const lost = new Set<string>();
  for (const [name, text] of Object.entries(want.calls)) for (const match of text.matchAll(TOKEN)) {
    const slot = want.slots[Number(match[1])];
    const place = seen.get(slot.key) ?? 0;
    seen.set(slot.key, place + 1);
    const old = before.get(`${slot.key}#${place}`), now = after.get(`${slot.key}#${place}`);
    if (old !== undefined && now !== undefined && !stored(slot.key, old, slot.value) && stored(slot.key, now, old)) lost.add(name);
  }
  return [...lost];
}

/** `text` without its import statements, so a change of imports is no change here. */
function withoutImports(text: string, lang: Lang): string {
  let out = "", last = 0;
  for (const entry of importStatements(text, lang)) {
    out += text.slice(last, entry.start);
    last = entry.end;
    const newline = /^\r?\n/.exec(text.slice(last));
    if (newline) last += newline[0].length;
  }
  return out + text.slice(last);
}

/** A statement's calls, each by its Java name with its text as written. */
function statedCalls(statement: string, lang: Lang): { name: string; text: string }[] {
  return (parseStatement(statement, lang)?.calls ?? []).map((call) => ({ name: javaName(call.name), text: statement.slice(call.start, call.end) }));
}

/** The settings a statement's calls hold, with what a call stands in for. */
function heldNames(calls: readonly { name: string }[]): Set<string> {
  const names = new Set(calls.map((call) => call.name));
  if (names.has("withTunablePID")) names.add("withPID");
  if (names.has("withFootprint")) { names.add("withFrame"); names.add("withBumpers"); }
  return names;
}

const NAME = /[A-Za-z_$][\w$]*(?:\s*(?:\.|::)\s*[A-Za-z_$][\w$]*)*/g;

/** The names in a text's code, and the text around them, comments and strings among it. */
function framed(text: string, lang: Lang): { frame: string; names: string[] } {
  const code = sourceMask(text, lang).code;
  const names: string[] = [];
  let frame = "", last = 0;
  for (const match of code.matchAll(NAME)) {
    frame += `${text.slice(last, match.index)}\0`;
    names.push(match[0].replace(/\s/g, ""));
    last = match.index + match[0].length;
  }
  return { frame: frame + text.slice(last), names };
}

/** Whether `to` is `name` as WPILib spells it in `year`, read from the names alone. */
function yearRename(name: string, to: string, lang: Lang, year: WpilibYear, resolves: (name: string) => boolean): boolean {
  const [older, newer] = year === "2027" ? [name, to] : [to, name];
  if (lang === "java") return older.startsWith("edu.wpi.first.") && newer.startsWith("org.wpilib.") && older.split(".").at(-1) === newer.split(".").at(-1);
  if (lang === "cpp") return /^frc::(?:Translation2d|Rotation2d|Pose2d)$/.test(older) && newer === `wpi::math::${older.slice(5)}` || older.startsWith("units::") && newer === `wpi::${older}`;
  const owner = (text: string) => text.slice(0, text.lastIndexOf(".") + 1);
  const letters = (text: string) => text.slice(text.lastIndexOf(".") + 1).replaceAll("_", "").toLowerCase();
  return owner(name) === owner(to) && letters(name) === letters(to) && resolves(name) && (year === "2027" ? !/[A-Z]/.test(to.slice(owner(to).length)) : /[A-Z]/.test(to.slice(owner(to).length)));
}

/** Whether `after` is `before` with only WPILib names respelled for `year`, and every other byte the same. */
function renamedForYear(before: string, after: string, lang: Lang, year: WpilibYear, scope: string): boolean {
  const a = framed(before, lang), b = framed(after, lang);
  if (a.frame !== b.frame || a.names.length !== b.names.length) return false;
  const resolves = lang === "python" ? pythonWpilibName(scope) : () => true;
  return a.names.every((name, index) => name === b.names[index] || yearRename(name, b.names[index], lang, year, resolves));
}

/** What an import statement brings in: the statement itself, or for Python each name with its module, since one statement can become two. */
function importKeys(statement: string, lang: Lang): string[] {
  const compact = statement.replace(/\s+/g, " ").trim();
  if (lang !== "python") return [compact.replace(/\s/g, "")];
  const from = /^from ([\w.]+) import (.*)$/.exec(compact);
  const names = (from ? from[2] : compact.replace(/^import /, "")).replace(/[()]/g, "").split(",").map((name) => name.trim()).filter(Boolean);
  return names.map((name) => `${from?.[1] ?? ""}:${name}`);
}

const allKeys = (text: string, lang: Lang) => importStatements(text, lang).flatMap((entry) => importKeys(entry.text, lang));

/** The name an import brings in, with the year's spelling taken out: a C++ include by its file, anything else by what it binds. */
function boundNames(statement: string, lang: Lang): string[] {
  const names = importedNames(lang === "python" ? sourceMask(statement, "python").code : statement, lang);
  return (lang === "cpp" ? names.slice(-1) : names).map((name) => name.replaceAll("_", "").toLowerCase());
}

/** An import of the original that the write dropped: only one Tempo wrote there may go. A WPILib one a change of year respells still brings in the same name. */
function lostImport(before: string, after: string, lang: Lang, tempoImports: string, moved: boolean): string | null {
  const have = new Set(allKeys(after, lang)), tempos = new Set(allKeys(tempoImports, lang));
  const bound = new Set(importStatements(after, lang).flatMap((entry) => boundNames(entry.text, lang)));
  for (const entry of importStatements(before, lang)) {
    const keys = importKeys(entry.text, lang);
    if (keys.every((name) => have.has(name) || tempos.has(name))) continue;
    if (!(moved && importYears(entry.text, lang).length && boundNames(entry.text, lang).every((name) => bound.has(name)))) return entry.text.trim();
  }
  return null;
}

/** Whether an import names something the libraries have only in the year other than `year`. */
const oldYearImport = (statement: string, lang: Lang, year: WpilibYear) => importYears(statement, lang).some((entry) => entry !== year);

/**
 * An old-year WPILib import a change of year would leave behind: any in a
 * whole setup file; in a team's file, one in Tempo's imports block or one the
 * config relies on, since the rest of that file is the team's.
 */
function staleImport(after: string, lang: Lang, year: WpilibYear, block: boolean, statement: string): string | null {
  const region = block ? blockRegions(after, lang, "config").imports : undefined;
  const inRegion = (offset: number) => {
    if (!region) return false;
    const line = after.slice(0, offset).split("\n").length - 1;
    return line > region.startLine && line < region.endLine;
  };
  for (const entry of importStatements(after, lang)) {
    if (!oldYearImport(entry.text, lang, year)) continue;
    const literals = lang === "cpp" && /<units\//.test(entry.text) && /\d_[A-Za-z]/.test(sourceMask(statement, "cpp").code);
    if (!block || inRegion(entry.start) || literals || usedBy(lang === "python" ? sourceMask(entry.text, "python").code : entry.text, statement, lang)) return entry.text.trim();
  }
  return null;
}

/** The member of `LimitsConfigs` each limit's number is written through. */
const LIMIT_KEYS: Readonly<Record<string, string>> = { maxVelocity: "maxV", maxAcceleration: "maxA", maxCentripetal: "maxC",
  maxAngularVelocity: "maxAngularVelocityRadS", maxAngularAcceleration: "maxAngularAccelerationRadS2" };

/** The calls and path limits a statement writes, with what a call stands in for. */
function writtenPaths(statement: string, lang: Lang): Set<string> {
  const calls = statedCalls(statement, lang);
  return new Set([...statedPaths(calls.map((call): [string, string] => [call.name, call.text]), lang), ...heldNames(calls)]);
}

/**
 * What the GUI states that `paths`, the written text, doesn't. A read keeps
 * the GUI's value for a call that isn't there, so a value counts only when the
 * text holds it. The exception is a setting the team's own statement leaves
 * out and the GUI hasn't changed, which stays left out.
 */
function unwritten(want: ChainSnapshot, paths: ReadonlySet<string>, config: RobotConfig, lang: Lang): string[] {
  const team = config.writtenCode?.[lang];
  const teamPaths = team ? writtenPaths(team.statement, lang) : null;
  const moved = team ? new Set(differingCalls(team.base, want, (_key, a, b) => a === b)) : null;
  const heldWhole = new Set((config.keptCode?.[lang]?.calls ?? []).filter((call) => call.group === null).map((call) => call.name));
  const value = (snapshot: ChainSnapshot, key: string) => snapshot.slots.find((slot) => slot.key === key)?.value;
  const leftOut = (path: string) => {
    if (!team || teamPaths!.has(path)) return false;
    const [name, member] = path.split(".");
    return member ? value(team.base, LIMIT_KEYS[member]) === value(want, LIMIT_KEYS[member]) : !moved!.has(name);
  };
  return want.stated.filter((path) => {
    const [name, member] = path.split(".");
    if (member && (name !== "withLimits" || !LIMIT_KEYS[member] || heldWhole.has(name))) return false;
    return !paths.has(path) && !leftOut(path);
  });
}

/** An import the write added where it can't serve the config: in a C++ conditional, or below a Python statement that uses it. */
function misplacedImport(before: string, after: string, lang: Lang): string | null {
  const had = new Set(allKeys(before, lang));
  const statement = configStatement(after, lang)?.start ?? after.length;
  for (const entry of importStatements(after, lang)) {
    if (importKeys(entry.text, lang).every((name) => had.has(name))) continue;
    if (lang === "cpp" && inConditional(after, entry.start) || lang === "python" && entry.start > statement) return entry.text.trim();
  }
  return null;
}

const MARKER = /^[\t ]*(?:\/\/|#)[\t ]*tempo:(?:begin|end)[\t ]+config(?:-imports)?[\t ]*\r?\n/gm;
const withoutBlanks = (text: string) => text.split(/\r?\n/).filter((line) => line.trim()).join("\n");

/** A file without its config block, the block's imports, every import statement and a byte order mark, which a block on the first line comes after. */
function surroundings(text: string, lang: Lang): string {
  const { block, imports } = blockRegions(text, lang, "config");
  const lines = text.replace(/^\uFEFF/, "").split(/(?<=\n)/);
  for (const region of [block, imports].filter((entry) => !!entry).sort((a, b) => b!.startLine - a!.startLine)) lines.splice(region!.startLine, region!.endLine - region!.startLine + 1);
  return withoutImports(lines.join(""), lang);
}

export interface SaveCheck {
  /** the file's name, for the message. */
  file: string;
  lang: Lang;
  year: WpilibYear;
  /** what the GUI holds and means to save. */
  config: RobotConfig;
  limits: RobotPathLimits;
  /** the whole file as it is, or null when the write creates it or replaces it whole. */
  before: string | null;
  /** the whole file as the write leaves it. */
  after: string;
  /** whether the config is a marked block of the file. */
  block: boolean;
  /** how the statement was edited from the team's text. */
  edit: ConfigEdit | null;
  /** the imports Tempo last wrote to this file, the only ones a write may take out. */
  tempoImports?: string;
  /** Tempo's version replaces the config in the file, as chosen, so the statement isn't compared with the one it replaces. */
  replaces?: boolean;
  /** the statement stays exactly as the file has it, for a move or a take-over. */
  keeps?: boolean;
  /** the user changed the WPILib year since this file was last read or written, the only case a name may change spelling. */
  respelled?: boolean;
}

/** Whether a write may go to the disk; throws `ConfigSaveError`, naming what to change by hand, when it may not. */
export function checkConfigSave({ file, lang, year, config, limits, before, after, block, edit, tempoImports = "", replaces = false, keeps = false, respelled = false }: SaveCheck): void {
  const stop = (what: string): never => { throw new ConfigSaveError(file, what); };
  const callNames = (names: Iterable<string>) => [...names].map((name) => `.${spelled(name, lang)}`).join(", ");
  const heldText = (text: string) => {
    const region = block ? blockRegions(text, lang, "config").block : undefined;
    return region ? blockText(region) : text;
  };
  if (block && !blockRegions(after, lang, "config").block) stop("the config");
  const nowText = heldText(after);
  const placed = configStatement(nowText, lang);
  if (!placed) return stop("the config");
  const wasText = before === null ? null : heldText(before);
  const was = wasText === null ? null : configStatement(wasText, lang);
  const moved = before !== null && respelled;
  // bytes outside the requested changes are the original's; a respelling counts only during a change of year, and only on a WPILib name.
  const same = (a: string, b: string) => a === b || moved && renamedForYear(a, b, lang, year, before ?? "");
  if (before !== null) {
    // with no recorded change of year, nothing brings in the other year's names to a file that shows which it uses.
    const shown = fileYears(before, lang);
    if (!moved && shown.length && fileYears(after, lang).some((entry) => !shown.includes(entry))) stop("the WPILib names");
    const lost = lostImport(before, after, lang, tempoImports, moved);
    if (lost) stop(lost);
    const misplaced = misplacedImport(before, after, lang);
    if (misplaced) stop(misplaced);
  }
  if (keeps) {
    if (before === null || !was || was.text !== placed.text) return stop("the config");
    const marked = !!blockRegions(before, lang, "config").block;
    if (marked ? withoutBlanks(surroundings(before, lang)) !== withoutBlanks(surroundings(after, lang)) : withoutImports(after.replace(MARKER, ""), lang) !== withoutImports(before, lang)) stop("the code around the config");
    return;
  }
  if (before !== null) {
    if (block) {
      const marked = !!blockRegions(before, lang, "config").block;
      // a first placement sets its block off with blank lines, in the file's own spacing.
      const around = (text: string) => marked ? surroundings(text, lang) : withoutBlanks(surroundings(text, lang));
      const original = marked || !was ? before : before.slice(0, was.start) + before.slice(was.end);
      if (around(original) !== around(after)) stop("the code around the config");
    } else if (was) {
      const outside = (text: string, at: { start: number; end: number }) => withoutImports(text.slice(0, at.start), lang) + text.slice(at.end);
      if (outside(before, was) !== outside(after, placed)) stop("the code around the config");
    }
  }
  // the text reads as what the GUI holds.
  const readAt = (text: string, whole: string) => {
    try { return discoverRobotConfig(block ? plainBlockNames(text, lang) : text, lang, config, {}, text, whole); }
    catch { return stop("the config"); }
  };
  const settings = { maxV: limits.maxV, maxA: limits.maxA, maxC: limits.maxC, autoPathLimits: limits.calculated ?? false };
  // what the text states, never the GUI's value standing in for it.
  const snapshotOf = (found: NonNullable<ReturnType<typeof readAt>>) => chainSnapshot(found.read ?? found.config, lang,
    pathLimitsForCode(importedPathLimits(found.defaults, settings, found.read ?? found.config, found.heldLimits), found.read ?? found.config));
  const found = readAt(nowText, after);
  if (!found) return stop("the config");
  const want = chainSnapshot(config, lang, limits);
  const missing = unwritten(want, writtenPaths(placed.text, lang), config, lang);
  if (missing.length) stop(callNames(missing.map((path) => path.split(".").at(-1)!)));
  // a change of year leaves no import spelled for the year it left.
  if (moved) {
    const stale = staleImport(after, lang, year, block, placed.text);
    if (stale) stop(stale);
  }
  const got = snapshotOf(found);
  const differ = differingCalls(want, got);
  if (differ.length) stop(callNames(differ));
  const calls = statedCalls(placed.text, lang);
  const names = heldNames(calls);
  if (was && !replaces) {
    const earlier = readAt(wasText!, before!);
    if (!earlier) return stop("the config");
    const wasSnapshot = snapshotOf(earlier);
    const lost = lostEdits(wasSnapshot, want, got);
    if (lost.length) stop(callNames(lost));
    const changed = new Set(differingCalls(wasSnapshot, want, (_key, a, b) => a === b));
    // a setting going from calculated to stated at the same value changes what its call states.
    const wasStated = new Set(wasSnapshot.stated), nowStated = new Set(want.stated);
    for (const path of [...nowStated].filter((entry) => !wasStated.has(entry))) changed.add(path.split(".")[0]);
    for (const path of [...wasStated].filter((entry) => !nowStated.has(entry))) changed.add(path.split(".")[0]);
    // a kept line taken off the Robot screen goes with its call, or from inside its group.
    const left = (config.keptCode?.[lang]?.calls ?? []).map((call) => `${call.group}:${call.text}`);
    for (const call of earlier.config.keptCode?.[lang]?.calls ?? []) {
      const at = left.indexOf(`${call.group}:${call.text}`);
      if (at >= 0) left.splice(at, 1);
      else changed.add(call.group ?? call.name);
    }
    if (changed.has("withPID")) changed.add("withTunablePID");
    if (changed.has("withTunablePID")) changed.add("withPID");
    const texts = calls.map((call) => call.text);
    const stated = new Set(want.stated);
    const problems = new Set<string>();
    for (const call of statedCalls(was.text, lang)) {
      // read-back keeps the GUI's value for a call that is gone, so a missing call is found here.
      if (stated.has(call.name) && !names.has(call.name)) problems.add(call.name);
      if (changed.has(call.name)) continue;
      const at = texts.findIndex((text) => same(call.text, text));
      if (at < 0) problems.add(call.name);
      else texts.splice(at, 1);
    }
    for (const name of changed) if (stated.has(name) && !names.has(name)) problems.add(name);
    if (problems.size) stop(callNames(problems));
    if (edit && !same(applySpans(edit.original, edit.spans), placed.text)) stop("the config");
  }
  // every line of the team's that Tempo can't read is still there.
  const compact = (text: string) => text.replace(/\s+/g, "");
  const held = (found.config.keptCode?.[lang]?.calls ?? []).map((call) => ({ group: call.group, text: compact(call.text) }));
  for (const call of config.keptCode?.[lang]?.calls ?? []) {
    const text = compact(call.text);
    const at = held.findIndex((entry) => entry.group === call.group && same(text, entry.text));
    if (at < 0) stop(call.text.length > 48 ? `${call.text.slice(0, 45)}...` : call.text);
    held.splice(at, 1);
  }
}
