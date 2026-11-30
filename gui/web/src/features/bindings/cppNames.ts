// the name a C++ export writes for each command: the pointer its path hooks
// and its drive commands pass, one object robot code owns. Java and Python
// write a command's own code names instead.
import { CODE_IDENTIFIER_PATTERN } from "../robot/robotStore";
import { SOURCE_KEYWORDS, symbolWords } from "../../code/codeName";
import { CPP_MACRO_NAMES } from "./cppMacros";
import { RESERVED_NAMES } from "./reservedNames";

/** a command as C++ naming reads it: its id, the name path events call it by (`name`, else `label`), and its C++ factory. */
export interface CppNamedCommand {
  readonly id: string;
  readonly label?: string;
  readonly name?: string;
  readonly codeRefs?: { readonly cpp: string };
}

/** a sensor as naming reads it: its label and its code name in each language. */
export interface NamedSensor {
  readonly id: string;
  readonly label: string;
  readonly codeRefs: { readonly java: string; readonly python: string; readonly cpp: string };
}

/** the name path events call a command by: its stored name, else its label. */
export function commandAlias(command: Pick<CppNamedCommand, "label" | "name">): string {
  return (command.name ?? command.label ?? "").trim();
}

/** each sensor's C++ name, which robot code declares and no handle may take. */
export function cppSensorNames(sensors: readonly Pick<NamedSensor, "codeRefs">[]): string[] {
  return sensors.map((sensor) => sensor.codeRefs.cpp.trim()).filter(Boolean);
}

/**
 * whether C++ can declare `name` as it is: letters, digits and underscores,
 * not starting with a digit, not a keyword, and not a name the standard
 * reserves (two underscores in a row anywhere, or a leading underscore before
 * a capital).
 */
export function isCppName(name: string): boolean {
  return CODE_IDENTIFIER_PATTERN.test(name) && !SOURCE_KEYWORDS.cpp.has(name)
    && !name.includes("__") && !/^_[A-Z]/.test(name);
}

/** a keyword, or a macro the preprocessor would replace (CPP_MACRO_NAMES): a name that takes a number. */
function numbered(name: string): boolean {
  return SOURCE_KEYWORDS.cpp.has(name) || CPP_MACRO_NAMES.has(name);
}

/**
 * a label's words as one lowerCamelCase name, or null when no word starts
 * with a letter A to Z. "Spin up" gives spinUp. A name cannot start with a
 * digit, so the words before the first one that starts with a letter go last:
 * "2 piece" gives piece2. The label is first put in Unicode compatibility
 * form with accents removed, so a ligature or a full-width letter becomes
 * its plain letters and an accented letter its base letter (symbolWords).
 * After that only A to Z and 0 to 9 are kept, and every other character
 * separates words, including letters with no plain form such as ß.
 */
export function cppNameFromLabel(label: string): string | null {
  const words = symbolWords(label);
  const first = words.findIndex((word) => /^[A-Za-z]/.test(word));
  if (first < 0) return null;
  return [...words.slice(first), ...words.slice(0, first)]
    .map((word, index) => index === 0 ? word.toLowerCase() : word[0].toUpperCase() + word.slice(1).toLowerCase())
    .join("");
}

/** the name a command's C++ handle starts from, before any number: its label as typed or converted, else its factory's. */
function handleBase(alias: string, factory: string): string | null {
  if (isCppName(alias)) return alias;
  const converted = cppNameFromLabel(alias);
  if (converted != null) return converted;
  return factory && isCppName(`${factory}Handle`) ? `${factory}Handle` : null;
}

/** a command's two C++ names beside its factory: the handle hooks and fallbacks pass, and
 *  the member that owns the command it points to (robotCodeStub). */
export interface CppCommandNames {
  readonly handle: string;
  readonly owner: string;
}

/** what allocateCppNames gives: each command's handle and owner, each factory it spelled for
 *  a command that had none, and every C++ name it holds, for names spelled after it. */
export interface CppAllocation {
  readonly names: Map<string, CppCommandNames>;
  readonly factories: Map<string, string>;
  readonly taken: Set<string>;
}

/**
 * Allocate each command's C++ handle and owner by command id. The name pool
 * includes RESERVED_NAMES, sensor names and preceding command factories.
 * Exports read handles here; `fill` derives blank factories from the same pool
 * at each command's turn.
 *
 * Path hooks and drive commands share a pointer to one command that robot code
 * owns and must keep alive. Derive the handle name from the stored event name,
 * or the label if none is stored.
 * Keep valid C++ names such as Intake; convert other labels to lowerCamelCase
 * (Spin up -> spinUp). Without an A to Z starting letter, use the factory name
 * plus Handle (日本 with factory makeJapan -> makeJapanHandle). The owner name
 * is the handle plus Owner (spinUpOwner).
 *
 * Allocate in creation order. Collisions with the pool or the command's own
 * factory take the first free suffix from 2 (spinUp2, spinUpOwner2,
 * make123Handle2). Derived factory and sensor names avoid all stored factories,
 * preserving existing names when adding entries. A typed factory matching an
 * earlier handle is reported by cppNameConflicts. A command with neither a
 * usable label nor a factory has no names.
 */
export function allocateCppNames(commands: readonly CppNamedCommand[], sensorNames: readonly string[] = [],
  fill?: (command: CppNamedCommand, taken: ReadonlySet<string>) => string): CppAllocation {
  const names = new Map<string, CppCommandNames>();
  const factories = new Map<string, string>();
  const seen = new Set<string>();
  const taken = new Set<string>([...RESERVED_NAMES.cpp, ...sensorNames]);
  // factories set on later commands: a spelled factory keeps clear of them, but a handle
  // does not, so a factory typed later to match a handle is reported, not renamed around.
  const stored = new Set(commands.map((command) => (command.codeRefs?.cpp ?? "").trim()).filter(Boolean));
  const free = (base: string, factory: string) => {
    let name = base;
    for (let suffix = 2; numbered(name) || taken.has(name) || name === factory; suffix++) name = `${base}${suffix}`;
    return name;
  };
  for (const command of commands) {
    // a repeated id is the command already named; the lookup keeps the first.
    if (seen.has(command.id)) continue;
    seen.add(command.id);
    let factory = (command.codeRefs?.cpp ?? "").trim();
    if (!factory && fill) {
      factory = fill(command, new Set([...taken, ...stored]));
      if (factory) { factories.set(command.id, factory); stored.add(factory); }
    }
    const base = handleBase(commandAlias(command), factory);
    if (base != null) {
      const handle = free(base, factory);
      taken.add(handle);
      const owner = free(`${handle}Owner`, factory);
      taken.add(owner);
      names.set(command.id, { handle, owner });
    }
    if (factory) taken.add(factory);
  }
  for (const factory of stored) taken.add(factory);
  return { names, factories, taken };
}

/** each command's C++ handle and owner (allocateCppNames). */
export function cppCommandNames(commands: readonly CppNamedCommand[], sensorNames: readonly string[] = []): Map<string, CppCommandNames> {
  return allocateCppNames(commands, sensorNames).names;
}

/** each command's C++ handle (cppCommandNames). */
export function cppCommandHandles(commands: readonly CppNamedCommand[], sensorNames: readonly string[] = []): Map<string, string> {
  return new Map([...cppCommandNames(commands, sensorNames)].map(([id, names]) => [id, names.handle]));
}

/** each command's C++ owner (cppCommandNames). */
export function cppCommandOwners(commands: readonly CppNamedCommand[], sensorNames: readonly string[] = []): Map<string, string> {
  return new Map([...cppCommandNames(commands, sensorNames)].map(([id, names]) => [id, names.owner]));
}

/** one name a C++ export writes: a command's handle or factory, or a sensor's name, keyed by what declares it. */
export interface CppNameUse {
  readonly name: string;
  /** `command:<id>` or `sensor:<id>`. */
  readonly owner: string;
}

/** a C++ name two or more commands or sensors share. */
export interface CppNameConflict {
  readonly name: string;
  /** what writes it, sensors first, then commands in the order they were created. */
  readonly owners: readonly string[];
}

/**
 * Find names shared by multiple commands or sensors in a C++ export.
 * cppCommandHandles separates handles from each other, their own factories
 * and all sensors. Remaining conflicts involve robot-code names: a shared
 * factory, a later factory matching an earlier handle, or a factory matching
 * a sensor. These require resolution in Commands & Sensors because each name
 * can be declared only once. `order` lists sensors, then commands in creation order.
 */
export function cppNameConflicts(uses: readonly CppNameUse[], order: readonly string[]): CppNameConflict[] {
  const byName = new Map<string, Set<string>>();
  for (const use of uses) byName.set(use.name, (byName.get(use.name) ?? new Set()).add(use.owner));
  const rank = (owner: string) => { const index = order.indexOf(owner); return index < 0 ? order.length : index; };
  return [...byName].filter(([, owners]) => owners.size > 1)
    .map(([name, owners]) => ({ name, owners: [...owners].sort((a, b) => rank(a) - rank(b)) }));
}
