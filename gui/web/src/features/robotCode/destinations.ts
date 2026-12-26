import type { Lang } from "../../planner/types";
import { SOURCE_KEYWORDS } from "../../code/codeName";
import type { ConfigHolder } from "./setupBlock";

/** The pieces of generated robot code: the robot config, the autos with their paths, and the waypoints. */
export type Piece = "setup" | "autos" | "poses";
export const PIECES: readonly Piece[] = ["setup", "autos", "poses"];

/** What each piece is called on screen. */
export const PIECE_NAME: Record<Piece, string> = { setup: "Robot config", autos: "Autos and paths", poses: "Waypoints" };

/**
 * The file a piece is written to, picked in a file dialog. `file`: Tempo
 * writes every line of it. `block`: the file is the team's, and Tempo keeps
 * one block in it.
 */
export interface CodeHome {
  /** the file, relative to the robot code folder; `fileLocation` says where it is on disk. */
  path: string;
  kind: "file" | "block";
  /**
   * A C++ header kept beside the sources in the code folder `src/main/cpp`.
   * Absent, a header whose code folder is `src/main/cpp` is under
   * `src/main/include`.
   */
  beside?: true;
  /** the package or namespace a whole file declares, with dots; absent when it declares none. */
  scope?: string;
  /**
   * A whole file: the class it declares, when it is not the one
   * `homeClassName` reads from the file's name. The autos' block: the class
   * whose constructor or body the block is in, recorded when the block is
   * added.
   */
  className?: string;
  /**
   * A Java or C++ config or waypoints block: the class the block is in, with
   * the package or namespaces and the outer classes its file declares around
   * it, as last read from the file. Code outside the file names the block's
   * members through all of it, so it is stored whole. Absent for a Python
   * block, which is in no class, and for a file not read yet.
   */
  holder?: ConfigHolder;
}

/** Whether two homes or placements name the same file on disk. */
export const sameFile = (a: { path: string; beside?: boolean } | undefined, b: { path: string; beside?: boolean } | undefined): boolean =>
  !!a && !!b && a.path === b.path && !a.beside === !b.beside;

export interface CodeDestinations {
  /** the pieces that have a file; a piece without one is shown to copy and never written. */
  homes: Partial<Record<Piece, CodeHome>>;
  /** false: generated autos do not register in the auto chooser (autosRegister). Absent: they do. */
  chooser?: false;
}

export type RobotCodeSettings = Record<Lang, CodeDestinations>;

/** No piece has a file until one is created or picked for it. */
export function defaultDestinations(): RobotCodeSettings {
  return { java: { homes: {} }, python: { homes: {} }, cpp: { homes: {} } };
}

const record = (value: unknown): Record<string, unknown> =>
  value !== null && typeof value === "object" && !Array.isArray(value) ? value as Record<string, unknown> : {};

const NAME = /^[A-Za-z_][A-Za-z0-9_]*$/;
const dotted = (value: unknown): value is string => typeof value === "string" && value.length <= 240 && value.split(".").every((part) => NAME.test(part));

const names = (value: unknown, least: number): value is string[] => Array.isArray(value) && value.length >= least && value.length <= 32
  && value.every((part) => typeof part === "string" && part.length <= 240 && NAME.test(part));

/** A stored holder, or null when it is malformed: a class needs a name, and every part is an identifier. */
function storedHolder(value: unknown): ConfigHolder | null {
  const holder = record(value);
  return names(holder.scope, 0) && names(holder.classes, 1) ? { scope: [...holder.scope], classes: [...holder.classes] } : null;
}

/** Whether a piece's block is one between Tempo's markers in a class, which its home names by `holder`. */
export const holderHome = (piece: Piece, home: Pick<CodeHome, "kind">): boolean => piece !== "autos" && home.kind === "block";

/**
 * A stored home, or null when it is malformed. A config or waypoints block
 * keeps its `holder` and no `className`; a whole file and the autos' block
 * keep their `className` and no `holder`.
 */
function storedHome(piece: Piece, value: unknown): CodeHome | null {
  const home = record(value);
  if (typeof home.path !== "string" || !validRelativeSource(home.path) || (home.kind !== "file" && home.kind !== "block")) return null;
  const holder = holderHome(piece, { kind: home.kind }) ? storedHolder(home.holder) : null;
  return { path: home.path, kind: home.kind, ...(home.beside === true ? { beside: true as const } : {}),
    ...(home.kind === "file" && dotted(home.scope) ? { scope: home.scope } : {}),
    ...(!holderHome(piece, { kind: home.kind }) && typeof home.className === "string" && NAME.test(home.className) ? { className: home.className } : {}),
    ...(holder ? { holder } : {}) };
}

/** Whether stored destinations are the ones kept before pieces had homes: a package and a class name per piece. */
export function legacyDestinations(value: unknown): boolean {
  const saved = record(value);
  return (["java", "python", "cpp"] as const).some((lang) => {
    const entry = record(saved[lang]);
    return !("homes" in entry) && ["packageName", "setupClass", "autosClass", "posesClass", "files"].some((key) => key in entry);
  });
}

/**
 * Destinations without the holder of any block home. A holder is what a file
 * of the open robot project declares, so choosing another project drops it,
 * and the file of the same name there is read anew.
 */
export function withoutHolders(settings: RobotCodeSettings): RobotCodeSettings {
  let result = settings;
  for (const lang of ["java", "python", "cpp"] as const) {
    if (!Object.values(settings[lang].homes).some((home) => home.holder)) continue;
    const homes = Object.fromEntries(Object.entries(settings[lang].homes).map(([piece, home]) => {
      const { holder: _holder, ...rest } = home;
      return [piece, rest];
    }));
    result = { ...result, [lang]: { ...settings[lang], homes } };
  }
  return result;
}

/** Stored destinations, with every malformed home left out. */
export function normalizeDestinations(value: unknown): RobotCodeSettings {
  const result = defaultDestinations();
  const saved = record(value);
  for (const lang of ["java", "python", "cpp"] as const) {
    const source = record(saved[lang]);
    const homes = record(source.homes);
    for (const piece of PIECES) {
      const home = storedHome(piece, homes[piece]);
      if (home) result[lang].homes[piece] = home;
    }
    if (source.chooser === false) result[lang].chooser = false;
  }
  return result;
}

/**
 * Whether autos can be left out of the chooser: each auto must then be held by
 * something robot code reads. Java autos are fields of their class, and a
 * whole autos file keeps every auto as a member of the class it declares. A
 * Python or C++ block in a team class's constructor keeps them in locals of
 * the constructor, which only the chooser's registry outlives.
 */
export function chooserOptional(destinations: CodeDestinations, lang: Lang): boolean {
  return lang === "java" || destinations.homes.autos?.kind === "file";
}

/** Why the chooser switch is locked on, where autos can't be left out of the chooser. */
export const CHOOSER_LOCKED = "Always on unless Tempo writes the whole autos file";

/** Whether generated autos register in the auto chooser: on unless turned off where it can be. */
export function autosRegister(destinations: CodeDestinations, lang: Lang): boolean {
  return destinations.chooser !== false || !chooserOptional(destinations, lang);
}

export function validRelativeSource(path: string): boolean {
  return path.length > 0 && path.length <= 1024 && !/[\\\x00-\x1f:]/.test(path)
    && path.split("/").every((part) => part !== "" && part !== "." && part !== "..");
}

/** A C++ header, by its extension. */
export const CPP_HEADER = /\.(?:h|hpp|hh)$/;

/** A file's name without its folder and extension. */
export const fileStem = (path: string) => path.split("/").at(-1)!.replace(/\.[^.]+$/, "");

const pascal = (stem: string) => stem.split("_").filter(Boolean).map((part) => part[0].toUpperCase() + part.slice(1)).join("");

/**
 * The class a file is named for: its name without the extension. A whole
 * Python autos file is a module named in snake case, and the class it
 * declares is that name in Pascal case.
 */
export function homeClassName(piece: Piece, lang: Lang, home: Pick<CodeHome, "path" | "kind" | "className">): string {
  if (home.className) return home.className;
  const stem = fileStem(home.path);
  return lang === "python" && piece === "autos" && home.kind === "file" ? pascal(stem) || stem : stem;
}

/**
 * The Java package a file's folder spells: the folders below `src/main/java`
 * when the code folder or the path runs through it, else the folders of the
 * path in the code folder.
 */
export function folderPackage(codebaseDir: string, path: string): string {
  const folders = [...codebaseDir.replace(/\\/g, "/").split("/"), ...path.split("/").slice(0, -1)].filter(Boolean);
  const java = folders.lastIndexOf("java");
  const below = java >= 2 && folders[java - 1] === "main" && folders[java - 2] === "src" ? folders.slice(java + 1) : path.split("/").slice(0, -1);
  return below.every((part) => NAME.test(part)) ? below.join(".") : "";
}

const identifier = (name: string, lang: Lang) => NAME.test(name) && !SOURCE_KEYWORDS[lang].has(name)
  && !(lang === "cpp" && (name.includes("__") || /^_[A-Z]/.test(name)));

const NAMING = "Use letters, digits and underscores, starting with a letter.";

/**
 * Whether generated code names a piece's Python file as a module: the
 * configure call imports the config's, the autos import the waypoints', and
 * a whole autos file is a module robot code imports. The autos' block in a
 * team file is imported by nothing Tempo writes.
 */
const importedModule = (piece: Piece, home: CodeHome) => piece !== "autos" || home.kind === "file";

/** A whole Java file that declares no package. */
const unpackaged = (home: CodeHome | undefined) => home?.kind === "file" && !home.scope;

/** Why the homes can't be written as they are, or null when they can. */
export function destinationIssue(destinations: CodeDestinations, lang: Lang): string | null {
  for (const piece of PIECES) {
    const home = destinations.homes[piece];
    if (!home) continue;
    const name = home.path.split("/").at(-1)!;
    if (lang === "python" && importedModule(piece, home)) {
      // an import spells every folder of the path as a package and the file as a module.
      const folder = home.path.split("/").slice(0, -1).find((part) => !identifier(part, lang));
      if (folder !== undefined) return `The folder ${folder} in ${home.path} can't be imported as a package. ${NAMING}`;
      if (!identifier(fileStem(home.path), lang)) return `${name} can't be imported as a module. ${NAMING}`;
    }
    // other files reach the config and the waypoints by including their file, which the build offers for headers only.
    if (lang === "cpp" && holderHome(piece, home) && !CPP_HEADER.test(home.path)) {
      return `The ${PIECE_NAME[piece].toLowerCase()} ${piece === "setup" ? "goes" : "go"} in a header so other files can include ${piece === "setup" ? "it" : "them"}. Pick a .h or .hpp file.`;
    }
    if (home.kind === "file") {
      // code names a Java or C++ file, and a Python autos file, by the class it declares.
      if ((lang !== "python" || piece === "autos") && !identifier(homeClassName(piece, lang, home), lang)) {
        return `${name} can't name a ${lang === "cpp" ? "struct" : "class"}. ${NAMING}`;
      }
      const shared = PIECES.find((other) => other !== piece && sameFile(destinations.homes[other], home));
      if (shared) return `Tempo writes all of ${name}, so it can hold one piece. Add the ${PIECE_NAME[shared].toLowerCase()} to a file of yours.`;
    }
    // Java code in a package can't import a class of the default package. The configure call and the code that creates
    // the autos are the team's, in the robot's package; the waypoints are named by the autos, unless those are in no package too.
    if (lang === "java" && unpackaged(home) && (piece !== "poses" || !unpackaged(destinations.homes.autos))) {
      return `${name} has no package, so robot code in a package can't use it. Create it in a package folder, such as the one Robot.java is in.`;
    }
  }
  return null;
}
