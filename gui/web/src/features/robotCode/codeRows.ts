// What a file's code area shows: the file as the next write leaves it with
// that write's diff and a band before each of Tempo's blocks, or for the files
// Tempo reads, the file with what Tempo uses from it marked.
import type { EditorBand, EditorChip, EditorDiff } from "../../components/code/CodeEditor";
import type { Lang } from "../../planner/types";
import type { PlainSlice } from "../sync/plainSource";
import type { BindingsState, CardAction, CodeFile } from "./codeFiles";
import { fileDiff, foldRuns, textLines } from "./codeDiff";
import { spotWords } from "./blockPlacement";

export interface BlockRange { slice: PlainSlice; start: number; end: number }

/** where each of Tempo's blocks sits in `text`, as 1-based first and last lines. */
export function blockRanges(text: string, slices: readonly PlainSlice[]): BlockRange[] {
  return slices.flatMap((slice) => {
    if (!slice.text) return [];
    const withContext = text.indexOf(slice.before + slice.text);
    const offset = withContext >= 0 ? withContext + slice.before.length : text.indexOf(slice.text);
    if (offset < 0) return [];
    const start = text.slice(0, offset).split("\n").length;
    const lines = slice.text.replace(/\r?\n$/, "").split("\n").length;
    return [{ slice, start, end: start + lines - 1 }];
  }).sort((a, b) => a.start - b.start);
}

/** the band's name and the spot it names for a block. */
export function blockLabel(id: PlainSlice["id"], lang: Lang, spot?: string): { title: string; where: string; movable: boolean } {
  const end = lang === "python" ? "end of __init__" : "end of the constructor";
  if (id.endsWith("imports")) {
    return { title: lang === "cpp" ? "Tempo's includes" : "Tempo's imports", where: lang === "cpp" ? "with your other includes" : "with your other imports", movable: false };
  }
  if (id === "autos-call") return { title: "Tempo's call to its autos method", where: end, movable: false };
  if (id === "config") return { title: "Tempo's robot config", where: "between Tempo's markers", movable: true };
  if (id === "poses") return { title: "Tempo's waypoints", where: "between Tempo's markers", movable: true };
  return { title: "Tempo's autos", where: spot === "class" ? "fields at the end of the class" : end, movable: true };
}

/** A code area's text and the diff the editor draws over it. */
export interface CodeArea { text: string; diff: EditorDiff }

const range = (from: number, to: number) => Array.from({ length: Math.max(0, to - from + 1) }, (_, index) => from + index);

/**
 * A file Tempo writes: the file as the next write leaves it, against the file
 * now. Every line of a whole generated file is Tempo's; in a team file only
 * the lines of Tempo's blocks are, and a band names each block. `folded`
 * collapses unchanged lines away from any change.
 */
export function writtenArea(file: CodeFile, lang: Lang, folded: boolean, onUnfold?: () => void, onPlace?: () => void,
  chips?: readonly CommandChip[]): CodeArea | null {
  if (file.after === null) return null;
  const diff = fileDiff(file.before ?? "", file.after);
  const count = textLines(file.after).length;
  // without tracked blocks (generated code with no robot project) every line shown is Tempo's.
  const all = file.whole || !file.slices;
  const ranges = all ? [] : blockRanges(file.after, file.slices ?? []);
  const owned = all ? range(0, count - 1) : ranges.flatMap((entry) => range(entry.start - 1, entry.end - 1));
  const bands: EditorBand[] = ranges.map((entry) => {
    const label = blockLabel(entry.slice.id, lang, file.generated?.destination.spot);
    // New code tracking on: the band names the spot the block is in, or that the next write moves it.
    const main = file.spot && label.movable && entry.slice.id !== "autos-call";
    const where = main && file.moves ? "Moves on the next write" : main && spotWords(file.spot!.next, lang)?.replace(/^(?:at the |as )/, "") || label.where;
    return { before: entry.start - 1, title: label.title, where,
      ...(label.movable && onPlace ? { action: { label: "Place…", title: "Shows where this block goes in the file", onClick: onPlace } } : {}) };
  });
  const lines = textLines(file.after);
  const placed = chips?.length ? commandChips(lines, ranges, chips) : [];
  // in a file with changes, a line with a chip stays in view so its action can't fold away.
  const folds = folded ? foldRuns(count, diff.touched.size ? new Set([...diff.touched, ...placed.map((chip) => chip.line)]) : diff.touched, new Set(bands.map((band) => band.before))) : [];
  return { text: lines.join("\n"), diff: { added: diff.added, removed: diff.removed, owned, bands, folds, onUnfold, ...(placed.length ? { chips: placed } : {}) } };
}

/** a chip for a command used in Tempo's block: "Add spinUp to Library" or "Mark it @TempoCommand". */
export interface CommandChip { name: string; call: boolean; label: string; title?: string; onClick: () => void }

/** each chip on the first line inside Tempo's blocks that uses its command. */
function commandChips(lines: readonly string[], ranges: readonly BlockRange[], chips: readonly CommandChip[]): EditorChip[] {
  return chips.flatMap((chip) => {
    const name = chip.name.replace(/[$]/g, "\\$");
    const use = chip.call ? new RegExp(`(?<![\\w$.])${name}\\s*\\(\\s*\\)`) : new RegExp(`(?<![\\w$.])${name}(?![\\w$]|\\s*\\()`);
    for (const range of ranges) {
      if (range.slice.id.endsWith("imports")) continue;
      for (let line = range.start - 1; line < range.end; line++) {
        if (use.test(lines[line] ?? "")) return [{ line, label: chip.label, title: chip.title, onClick: chip.onClick }];
      }
    }
    return [];
  });
}

/** A constants file: lines that define a bound constant show as Tempo's input. */
export function constantArea(source: string, names: readonly string[]): CodeArea {
  const bound = names.map((name) => name.split(".").at(-1)!).filter(Boolean);
  const uses = (text: string) => bound.some((name) => new RegExp(`\\b${name.replace(/[$]/g, "\\$")}\\s*=`).test(text));
  const lines = textLines(source);
  return { text: lines.join("\n"), diff: { added: [], removed: [], imported: lines.flatMap((text, index) => uses(text) ? [index] : []) } };
}

const MARKERS: Record<Lang, Record<"command" | "sensor", string>> = {
  java: { command: "@TempoCommand", sensor: "@TempoSensor" },
  python: { command: "tempo_command", sensor: "tempo_sensor" },
  cpp: { command: "TEMPO_COMMAND", sensor: "TEMPO_SENSOR" },
};

/**
 * The commands and sensors found in the robot project, one line each; new
 * ones show as additions. A new one has an "Add … to Library" chip, and a
 * command Tempo can mark a "Mark it @TempoCommand" chip.
 */
export function bindingArea(bindings: BindingsState, lang: Lang, onChip?: (action: CardAction) => void): CodeArea {
  const lines = bindings.found.map((entry) => {
    const reference = `${entry.name}${entry.call ? "()" : ""}`;
    const state = entry.unusable ? "can't be used" : entry.inLibrary ? "in Library" : "new";
    return entry.spotted ? `${reference}   // used in Tempo's autos, ${state}` : `${MARKERS[lang][entry.kind]} ${reference}   // ${state}`;
  });
  const marks = new Set(bindings.markable.map((entry) => entry.name));
  const chips: EditorChip[] = onChip ? bindings.found.flatMap((entry, line) => {
    if (!entry.inLibrary && !entry.unusable) {
      return [{ line, label: `Add ${entry.name} to Library`, onClick: () => onChip({ id: "add-library", label: "", name: entry.name }) }];
    }
    if (entry.kind === "command" && marks.has(entry.name)) {
      return [{ line, label: "Mark it @TempoCommand", title: `Adds @TempoCommand to ${entry.name} and keeps a backup`,
        onClick: () => onChip({ id: "mark-command", label: "", name: entry.name }) }];
    }
    return [];
  }) : [];
  return { text: lines.join("\n"), diff: { added: bindings.found.flatMap((entry, index) => entry.inLibrary ? [] : [index]), removed: [],
    ...(chips.length ? { chips } : {}) } };
}

/** A whole new file's first lines, every one added: the setup guide's preview. */
export function addedArea(text: string): CodeArea {
  const lines = textLines(text);
  return { text: lines.join("\n"), diff: { added: range(0, lines.length - 1), removed: [] } };
}

/** A restore: the backup's text, against the file now. */
export function restoreArea(current: string, backup: string, folded: boolean, onUnfold: () => void): CodeArea {
  const diff = fileDiff(current, backup);
  const folds = folded ? foldRuns(textLines(backup).length, diff.touched) : [];
  return { text: textLines(backup).join("\n"), diff: { added: diff.added, removed: diff.removed, folds, onUnfold } };
}
