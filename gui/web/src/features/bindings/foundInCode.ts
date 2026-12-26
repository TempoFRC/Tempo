// What the robot project offers Library: commands and sensors marked in code,
// and commands Tempo's autos use that Library lacks, plus the two scan
// settings: adding new ones automatically, and offering to mark the commands
// Tempo's autos use.
import { create } from "zustand";
import { useEffect } from "react";
import type { Lang } from "../../planner/types";
import { readPreference, writePreference } from "../../workspace/preferences";
import { logActivity } from "../robotCode/codeActivity";
import { sourceLocation } from "../robotCode/where";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { clearProjectDiscovery, discoveredReference } from "./BindingDiscovery";
import { trackingKey, writtenFile } from "../robotCode/writtenFiles";
import { inspectPlainSource } from "../sync/plainSource";
import { bindingReferenceIssue } from "./BindingReference";
import { mergeDiscovered, type DiscoveredBinding } from "./codeDiscovery";
import { useBindingsStore } from "./bindingsStore";
import { commandUses, sensorUses } from "./bindingUses";
import { useProjectStore } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { markJavaCommand, spottedBindings, spottedReference, type ProjectFinds, type SpottedCommand } from "./spottedCommands";
import type { WorkspaceBindings } from "./bindingsModel";


/** why a found entry cannot be added as it stands, or undefined when it can. */
export function foundIssue(entry: DiscoveredBinding, bindings: WorkspaceBindings, language: Lang): string | undefined {
  const reference = discoveredReference(entry);
  const existing = (entry.kind === "command" ? bindings.commands : bindings.sensors).find((item) => item.label.trim() === entry.name);
  return entry.unusable || (bindingReferenceIssue(reference, language, entry.kind)
    || (existing?.codeRefs[language] ? `Code name "${reference}" is already used` : undefined));
}


const fileName = (path: string) => path.split(/[\\/]/).at(-1) ?? path;

/**
 * What Library lacks, marked entries first, then commands Tempo's autos use
 * that no marked entry names (`spotted: true`). And the commands Tempo's autos
 * use that Library has but that carry no `@TempoCommand`: the ones Tempo can
 * offer to mark (Java only, and only once the annotation list was read).
 */
export function foundEntries(finds: ProjectFinds, bindings: WorkspaceBindings, lang: Lang, listRead: boolean): {
  missing: DiscoveredBinding[]; unmarked: SpottedCommand[];
} {
  const inLibrary = (kind: DiscoveredBinding["kind"], reference: string) =>
    (kind === "command" ? bindings.commands : bindings.sensors).some((item) => item.codeRefs[lang] === reference);
  const listed = new Set(finds.found.filter((entry) => entry.kind === "command").map(discoveredReference));
  const missing = [...finds.found, ...spottedBindings(finds)].filter((entry) => !inLibrary(entry.kind, discoveredReference(entry)));
  const unmarked = lang === "java" && listRead
    ? finds.spotted.filter((entry) => !entry.marked && !listed.has(spottedReference(entry)) && inLibrary("command", spottedReference(entry))) : [];
  return { missing, unmarked };
}

/** "feed() marked @TempoCommand in RobotContainer.java" or "spinUp used in Tempo's autos, not marked yet". */
export function foundLine(entry: DiscoveredBinding, lang: Lang): string {
  if (entry.spotted) return `${entry.name} used in Tempo's autos, not marked yet`;
  const marker = lang === "java" ? `@${entry.kind === "command" ? "TempoCommand" : "TempoSensor"}`
    : lang === "python" ? `with ${entry.kind === "command" ? "tempo_command" : "tempo_sensor"}` : `with ${entry.kind === "command" ? "TEMPO_COMMAND" : "TEMPO_SENSOR"}`;
  return `${discoveredReference(entry)} marked ${marker} in ${fileName(entry.file ?? entry.where.split(".").join("/"))}`;
}

/** "Add to Library", "Add both to Library", "Add all to Library". */
export const addLabel = (count: number) => count === 1 ? "Add to Library" : count === 2 ? "Add both to Library" : "Add all to Library";

export interface ScanSettings {
  /** add what is found to Library as it appears. */
  autoAdd: boolean;
  /** offer to mark the commands Tempo's autos use with @TempoCommand. */
  offerMark: boolean;
}

const KEY = "tempo.codeScan.v1";

function readSettings(): ScanSettings {
  try {
    const stored = JSON.parse(readPreference(KEY) ?? "{}") as Partial<ScanSettings>;
    return { autoAdd: stored.autoAdd === true, offerMark: stored.offerMark !== false };
  } catch { return { autoAdd: false, offerMark: true }; }
}

export const useScanSettings = create<ScanSettings & { set: (change: Partial<ScanSettings>) => void }>((set, get) => ({
  ...readSettings(),
  set: (change) => {
    set(change);
    const { autoAdd, offerMark } = get();
    try { writePreference(KEY, JSON.stringify({ autoAdd, offerMark })); } catch { /* the setting holds for this session. */ }
  },
}));

/** commands an Undo took back out of Library; auto-add leaves them out until the app restarts. */
const undone = new Set<string>();
/** each entry an add made, as it made it, while the app runs. Undo takes back only an entry still just that. */
const addedAs = new Map<string, string>();
const undoneKey = (lang: Lang, entry: Pick<DiscoveredBinding, "kind" | "name" | "call">) => `${lang}:${entry.kind}:${discoveredReference(entry)}`;

const nameList = (names: string[]) => names.length <= 2 ? names.join(" and ") : `${names.slice(0, -1).join(", ")} and ${names.at(-1)}`;

/** Adds found entries to Library and logs it with an Undo. Returns how many were added. */
export function addFoundToLibrary(entries: readonly DiscoveredBinding[], lang: Lang, automatic: boolean): number {
  const current = useBindingsStore.getState().bindings;
  const before = new Set([...current.commands, ...current.sensors].map((item) => item.id));
  const merged = mergeDiscovered(current, entries, lang).bindings;
  const added = [...merged.commands, ...merged.sensors].filter((item) => !before.has(item.id));
  // a found name can also fill in the code name of a Library entry with its label.
  if (JSON.stringify(merged) !== JSON.stringify(current)) useBindingsStore.getState().setBindings(merged);
  if (!added.length) return 0;
  const stored = useBindingsStore.getState().bindings;
  for (const item of [...stored.commands, ...stored.sensors]) if (added.some((entry) => entry.id === item.id)) addedAs.set(item.id, JSON.stringify(item));
  const named = added.flatMap((item) => entries.find((entry) => discoveredReference(entry) === item.codeRefs[lang]) ?? []);
  const commands = named.filter((entry) => entry.kind === "command").length;
  const what = commands === named.length ? commands === 1 ? "a command" : `${commands} commands`
    : commands === 0 ? named.length === 1 ? "a sensor" : `${named.length} sensors` : `${named.length} commands and sensors`;
  const detail = nameList(named.map((entry) => `${entry.name} (${entry.spotted ? "used in Tempo's autos" : `marked in ${fileName(entry.file ?? entry.where)}`})`));
  logActivity({ tone: "success", icon: "check", title: `Added ${what} to Library`,
    detail: `${detail}.${automatic ? " Auto-add is on." : ""}`, actions: ["undo-library"], library: added.map((item) => item.id) });
  return added.length;
}

/**
 * Takes the Library entries an add made back out, if they are still there as
 * the add made them and nothing uses them. An entry edited or used since stays,
 * and the log says so: Delete in Commands or Sensors removes it with its own
 * warning.
 */
export function undoLibraryAdd(ids: readonly string[]): void {
  const library = useBindingsStore.getState().bindings, projects = useProjectStore.getState(), editor = useEditorStore.getState();
  // a code-only step keeps its code, so it reads as it was stored once the command is gone: only references by id or path alias count.
  const sources = { autos: projects.autos, paths: projects.paths, draftPathId: editor.pathId, draftWaypoints: editor.waypoints, commands: [] };
  const remove = new Set<string>(), kept: string[] = [];
  for (const id of ids) {
    const command = library.commands.find((entry) => entry.id === id), sensor = library.sensors.find((entry) => entry.id === id);
    const item = command ?? sensor;
    if (!item) continue;
    const used = command ? commandUses(id, command.name ?? command.label, sources).length > 0 : sensorUses(id, sources).length > 0;
    if (addedAs.get(id) === JSON.stringify(item) && !used) remove.add(id);
    else kept.push(item.label);
  }
  if (kept.length) {
    logActivity({ tone: "muted", icon: "undo", title: `Kept ${kept.length === 1 ? "an entry" : `${kept.length} entries`} in Library`,
      detail: `${nameList(kept)} changed or came into use after the add. Delete ${kept.length === 1 ? "it" : "them"} in Commands or Sensors to remove ${kept.length === 1 ? "it" : "them"}.`, actions: [] });
  }
  if (!remove.size) return;
  for (const id of remove) addedAs.delete(id);
  useBindingsStore.getState().setBindings((current) => {
    for (const item of [...current.commands.map((entry) => ({ ...entry, kind: "command" as const })), ...current.sensors.map((entry) => ({ ...entry, kind: "sensor" as const }))]) {
      if (!remove.has(item.id)) continue;
      // the add may have been made under another language than the one shown now.
      for (const lang of ["java", "python", "cpp"] as const) {
        const reference = item.codeRefs[lang];
        if (reference) undone.add(`${lang}:${item.kind}:${reference}`);
      }
    }
    return { ...current, commands: current.commands.filter((item) => !remove.has(item.id)), sensors: current.sensors.filter((item) => !remove.has(item.id)) };
  });
}

/** With auto-add on, adds what the project offers Library as it is found. */
export function useAutoAddFound(finds: ProjectFinds & { state: string }, lang: Lang): void {
  const autoAdd = useScanSettings((state) => state.autoAdd);
  const bindings = useBindingsStore((state) => state.bindings);
  useEffect(() => {
    if (!autoAdd || finds.state !== "ready") return;
    const { missing } = foundEntries(finds, bindings, lang, true);
    // only new entries: filling in the code name of an entry already in Library is left to its Add button.
    const labelled = (entry: DiscoveredBinding) => (entry.kind === "command" ? bindings.commands : bindings.sensors).some((item) => item.label.trim() === entry.name);
    const addable = missing.filter((entry) => !foundIssue(entry, bindings, lang) && !undone.has(undoneKey(lang, entry)) && !labelled(entry));
    if (addable.length) addFoundToLibrary(addable, lang, true);
  }, [autoAdd, finds, bindings, lang]);
}

/** where Tempo's import block sits in the autos file, when Tempo tracks one there. */
function tempoImports(source: string, root: string, path: string): { start: number; end: number } | undefined {
  const slices = writtenFile(trackingKey(root, "java", path), "autos")?.slices;
  if (!slices) return undefined;
  try {
    const region = inspectPlainSource(source.replace(/\r\n?/g, "\n"), "java", slices).find((entry) => entry.id === "autos-imports");
    return region ? { start: region.start, end: region.end } : undefined;
  } catch { return undefined; }
}

/**
 * Marks a Java command member `@TempoCommand` in the autos file: the one
 * edit Tempo makes outside its blocks. It writes only while the file is what
 * was just read, keeps a backup and logs the write.
 */
export async function markCommand(codebaseDir: string, file: string, name: string): Promise<void> {
  const { root, path } = sourceLocation(codebaseDir, "java", file);
  await withSourceLock(async () => {
    const current = await readCodeFile(root, path);
    const result = await writeCodeFile(root, path, current, markJavaCommand(current, name, tempoImports(current, root, path)));
    logActivity({ tone: "success", icon: "pencil", title: `Marked ${name} @TempoCommand`,
      detail: `In ${fileName(path)}. Renaming or deleting it now fails the build instead of breaking an auto.${result.backupPath ? " Backup kept." : ""}`,
      actions: result.backupId ? ["restore-backup"] : [], backup: result.backupId ? { root, path, id: result.backupId } : undefined });
  });
  clearProjectDiscovery();
}

/** commands whose mark offer was dismissed with Not now, while the app runs. */
export const useMarkOffers = create<{ dismissed: Record<string, boolean> }>(() => ({ dismissed: {} }));
export const dismissMark = (name: string) => useMarkOffers.setState({ dismissed: { ...useMarkOffers.getState().dismissed, [name]: true } });
