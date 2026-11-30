// The class each stored block home is in, read from the robot project when
// the settings load. A home stored before homes recorded the class, or made
// from destinations older than homes, names its file alone; code that names
// the block's members from outside needs the class the file declares around
// it, so each such file is read once and the home keeps what it declares.
import type { Lang } from "../../planner/types";
import { findSourceDestinations } from "../sync/sourceDestinations";
import { fileStem, holderHome, PIECES, type CodeHome, type RobotCodeSettings } from "./destinations";
import { blockHolder } from "./setupBlock";
import { fileLocation } from "./where";

/** Reads a file of the robot project by its folder and its path there; rejects when it can't be read. */
export type CodeFileReader = (root: string, path: string) => Promise<unknown>;

/** The class whose constructor, method or body holds `start`..`end` of a file. */
export function classAround(source: string, lang: Lang, start: number, end: number): string | undefined {
  const found = findSourceDestinations(source, lang, "autos");
  const holder = found.find((entry) => entry.kind !== "class" && entry.bodyStart <= start && end <= entry.bodyEnd)
    ?? found.find((entry) => entry.classBodyStart <= start && end <= entry.classBodyEnd);
  return holder?.className || undefined;
}

/**
 * `robotCode` with the class of each block home that records none, read
 * from the home's file in the code folder `codebaseDir`. A config or
 * waypoints block gets its holder: the class its markers are in, or without
 * the block the class the file is named for, with the package or namespaces
 * and outer classes around it. The autos' block gets the class that holds
 * `autosText`, the text Tempo tracks of it in that file, where the file
 * holds that text once. A file that can't be read, or declares no such
 * class, leaves its home as it is.
 */
export async function readBlockClasses(robotCode: RobotCodeSettings, codebaseDir: string, read: CodeFileReader,
  autosText: (lang: Lang, home: CodeHome) => string | undefined = () => undefined): Promise<RobotCodeSettings> {
  const result: RobotCodeSettings = { java: { ...robotCode.java }, python: { ...robotCode.python }, cpp: { ...robotCode.cpp } };
  for (const lang of ["java", "python", "cpp"] as const) {
    for (const piece of PIECES) {
      const home = robotCode[lang].homes[piece];
      if (!home || home.kind !== "block" || !codebaseDir) continue;
      const marked = holderHome(piece, home);
      // a Python config or waypoints block is in no class.
      if (marked ? home.holder || lang === "python" : home.className) continue;
      const text = marked ? undefined : autosText(lang, home);
      if (!marked && !text) continue;
      const location = fileLocation(codebaseDir, lang, home);
      const source = await read(location.root, location.path).catch(() => null);
      if (typeof source !== "string") continue;
      let next: CodeHome | null = null;
      if (marked) {
        const holder = blockHolder(source, lang, piece === "setup" ? "config" : "poses", fileStem(home.path));
        if (holder) next = { ...home, holder };
      } else {
        const at = source.indexOf(text!);
        const className = at >= 0 && source.indexOf(text!, at + 1) < 0 ? classAround(source, lang, at, at + text!.length) : undefined;
        if (className) next = { ...home, className };
      }
      if (next) result[lang] = { ...result[lang], homes: { ...result[lang].homes, [piece]: next } };
    }
  }
  return result;
}
