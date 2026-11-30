// Where each piece of generated robot code is written: the file picked for it
// and the spot its block takes there.
import type { Lang } from "../../planner/types";
import { CPP_HEADER, fileStem, holderHome, homeClassName, PIECE_NAME, type CodeDestinations, type Piece } from "./destinations";
import type { ConfigHolder } from "./setupBlock";

/** the top of a file, module level below the imports (Python), a class body,
 *  the body of the class's constructor (Python: `__init__`), or a file of its own. */
export type Spot = "top" | "module" | "class" | "constructor" | "file";
export interface Placement {
  /** the file's name, without its folder. */
  file: string;
  spot: Spot;
  /** the file, relative to the robot code folder. */
  path: string;
  /** the class a whole file declares, or the class a block in a team file is in. */
  className?: string;
  /** a C++ header kept beside the sources in the code folder (`CodeHome.beside`). */
  beside?: true;
  /** the package or namespace a whole file declares. */
  packageName?: string;
  /** the file is the team's, and the piece is a block in it. */
  connected?: boolean;
  /** the class a config or waypoints block is in with everything its file declares around it, once the file has been read (`CodeHome.holder`). */
  holder?: ConfigHolder;
}

/** Where a piece is written, or null while it has no file and is only shown to copy. */
export function placement(piece: Piece, lang: Lang, destinations?: CodeDestinations): Placement | null {
  const home = destinations?.homes[piece];
  if (!home) return null;
  const file = home.path.split("/").at(-1)!;
  const beside = home.beside ? { beside: true as const } : {};
  if (home.kind === "file") {
    return { file, path: home.path, spot: "file", className: homeClassName(piece, lang, home), packageName: home.scope ?? "", ...beside };
  }
  const spot: Spot = piece === "autos" ? lang === "java" ? "class" : "constructor" : lang === "python" ? "module" : "class";
  const stem = fileStem(home.path);
  // a home that records no class: the file is taken to declare the class it is named for. A Python module is not
  // named for the class whose constructor takes the autos, so the file's first constructor takes them.
  const recorded = holderHome(piece, home) ? home.holder?.classes.at(-1) : home.className;
  const className = recorded ?? (/^[A-Za-z_]\w*$/.test(stem) && !(lang === "python" && piece === "autos") ? stem : undefined);
  return { file, path: home.path, spot, connected: true, ...(className ? { className } : {}), ...beside,
    ...(holderHome(piece, home) && home.holder ? { holder: home.holder } : {}) };
}

/** A piece as lesson text and the Code screen's list name it: its file once it has one, else the piece. */
export function pieceLabel(piece: Piece, lang: Lang, destinations: CodeDestinations): string {
  return placement(piece, lang, destinations)?.file ?? PIECE_NAME[piece];
}

/** Lesson text names a piece's row as `{file:<id>}`; this spells it for the current homes. */
export function withDestinationFiles(text: string, lang: Lang, destinations: CodeDestinations): string {
  return text.replace(/\{file:(setup|autos|poses)\}/g, (_match, id: Piece) => pieceLabel(id, lang, destinations));
}

/**
 * The team file autos are a block in, whose own members are the only bare
 * names they can use. A whole autos file receives its commands and sensors as
 * constructor parameters, so any annotated member can be used and this is
 * empty; so it is while the autos have no file.
 */
export function insertedAutosFile(lang: Lang, destinations: CodeDestinations): string {
  const autos = placement("autos", lang, destinations);
  return autos?.connected ? autos.path : "";
}

const HEADER = CPP_HEADER;

/**
 * Where a file named by its path alone is read and written. GradleRIO
 * compiles C++ sources from src/main/cpp and puts src/main/include on the
 * include path, so a header whose robot folder is src/main/cpp is under
 * src/main/include, where `#include "<path>"` finds it.
 */
export function sourceLocation(root: string, lang: Lang, path: string): { root: string; path: string } {
  if (lang !== "cpp" || !HEADER.test(path)) return { root, path };
  const main = /^(.*[\\/]src[\\/]main)[\\/]cpp[\\/]*$/.exec(root);
  return main ? { root: main[1], path: `include/${path}` } : { root, path };
}

/**
 * Where a piece's file is read and written, from its home or placement: a
 * C++ header kept beside the sources is in the code folder, and every other
 * file is where `sourceLocation` puts its path.
 */
export function fileLocation(root: string, lang: Lang, at: { path: string; beside?: boolean }): { root: string; path: string } {
  return at.beside ? { root, path: at.path } : sourceLocation(root, lang, at.path);
}

/** The folder file dialogs open in and return paths relative to: the code folder, or for C++ the folder above `cpp` and `include`. */
export function pickRoot(root: string, lang: Lang): string {
  return sourceLocation(root, lang, "x.h").root;
}

/**
 * What a home keeps for a file picked `picked` below `pickRoot`: its path, and
 * for a C++ header under src/main/cpp that it is beside the sources. With the
 * code folder src/main/cpp, a file GradleRIO would not build is refused: a
 * source under src/main/include, and any file outside both folders. Any
 * other code folder holds every file it is picked in.
 */
export function homePath(root: string, lang: Lang, picked: string): { path: string; beside?: true } {
  if (pickRoot(root, lang) === root) return { path: picked };
  const header = HEADER.test(picked);
  if (picked.startsWith("include/")) {
    if (!header) throw new Error("GradleRIO compiles sources only from src/main/cpp. Pick a source file there.");
    return { path: picked.slice("include/".length) };
  }
  if (picked.startsWith("cpp/")) return { path: picked.slice("cpp/".length), ...(header ? { beside: true as const } : {}) };
  throw new Error("GradleRIO builds only src/main/cpp and src/main/include. Pick a file in one of them.");
}

/**
 * The path a C++ `#include "..."` names `header` by. A header under the
 * include folder is named by its path there. A header beside the sources is
 * on no include path, so the compiler finds it relative to the including
 * file `from`; with no including file known, the path is relative to the
 * code folder.
 */
export function includePath(header: { path: string; beside?: boolean }, from?: { path: string; beside?: boolean }): string {
  if (!header.beside || !from) return header.path;
  const onDisk = (at: { path: string; beside?: boolean }) => [HEADER.test(at.path) && !at.beside ? "include" : "cpp", ...at.path.split("/")];
  const target = onDisk(header), folder = onDisk(from).slice(0, -1);
  let shared = 0;
  while (shared < folder.length && shared < target.length - 1 && folder[shared] === target[shared]) shared++;
  return [...folder.slice(shared).map(() => ".."), ...target.slice(shared)].join("/");
}
