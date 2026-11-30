// What a read-back import took from a robot file, kept so it can be undone:
// the workspace documents from before the import, and for an import that
// settled a conflict, what Tempo tracked in the file before it. The Code
// screen's cards and Activity, and the Robot screen's toast, read the same
// events. Events live for the session and belong to the workspace they were
// made in.
import { create } from "zustand";
import { measurement, type QuantityText } from "../../units/measurements";
import { workspaceGeneration } from "../../workspace/activity";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import type { NamedPose } from "../poses/poseStore";
import type { RobotConfig } from "../robot/robotStore";
import { defaultPathLimits, type DefaultPathLimits } from "../robot/defaultLimits";
import { configuredAngularLimits } from "../robot/angularLimits";
import { ROBOT_CONSTANT_FIELDS } from "../robot/constantBindings";
import { useSettingsStore } from "../settings/settingsStore";
import { bothChangeOf, readBackFile, useCodeSyncStore, type ReadBackSource } from "../sync/syncStore";
import type { WrittenFile } from "./writtenFiles";

/** One setting an import changed, as Robot shows it. */
export interface ImportChange {
  label: string;
  before: QuantityText;
  after: QuantityText;
  /** the Robot card that shows it, such as "Wheels". */
  card: string;
}

/** The documents an import replaced, each as it was before (null: the import added it) and as the import left it (null: removed). */
export type DocumentUndo =
  | { kind: "documents"; paths: Record<string, { before: PathProject | null; after: PathProject | null }>;
    autos: Record<string, { before: AutoProject | null; after: AutoProject | null }> }
  | { kind: "config"; before: { config: RobotConfig; limits: DefaultPathLimits }; after: { config: RobotConfig; limits: DefaultPathLimits } }
  | { kind: "poses"; poses: Record<string, { before: NamedPose | null; after: NamedPose | null }> };

export interface ImportEvent {
  id: number;
  source: ReadBackSource;
  /** the file's name. */
  file: string;
  at: number;
  /** the workspace the import changed; Undo applies only there. */
  workspace: number;
  /** the names of the documents imported, or the settings changed. */
  names: string[];
  changes: ImportChange[];
  undo: DocumentUndo;
  /**
   * The import settled a conflict by taking the file's version: `by` is
   * whoever chose it. Undo also puts back what Tempo tracked before, so the
   * conflict shows again.
   */
  resolved?: { by: "you" | "policy"; key: string; tracking: WrittenFile | undefined; after: WrittenFile; source: string };
  undone?: boolean;
}

interface ImportState {
  events: Record<number, ImportEvent>;
  /** the setup import the Robot screen shows, until dismissed. */
  toast: number | null;
  /** what Undo of the toast's import did, shown in its place. */
  toastResult: { text: string; error: boolean } | null;
  /**
   * Files whose conflict an Undo showed again, by read-back, with the file's
   * text then: while the file still reads so, My code wins leaves the choice
   * to the card.
   */
  askAgain: Partial<Record<ReadBackSource, string>>;
  dismissToast: () => void;
}

let next = 1;

export const useImportStore = create<ImportState>((set) => ({
  events: {},
  toast: null,
  toastResult: null,
  askAgain: {},
  dismissToast: () => set({ toast: null, toastResult: null }),
}));

/** The paths and autos an import touched, each as it was before and as the import left it. */
export function documentsUndo(before: { paths: Record<string, PathProject>; autos: Record<string, AutoProject> },
  after: { paths: Record<string, PathProject>; autos: Record<string, AutoProject> }, paths: readonly string[], autos: readonly string[]): DocumentUndo {
  const pick = <T>(ids: readonly string[], then: Record<string, T>, now: Record<string, T>) =>
    Object.fromEntries(ids.map((id) => [id, { before: then[id] ?? null, after: now[id] ?? null }]));
  return { kind: "documents", paths: pick(paths, before.paths, after.paths), autos: pick(autos, before.autos, after.autos) };
}

/** The robot configuration and the default path limits that go with it. */
export function configUndo(config: RobotConfig, settings: DefaultPathLimits): { config: RobotConfig; limits: DefaultPathLimits } {
  const { maxV, maxA, maxC, autoPathLimits } = settings;
  return { config, limits: { maxV, maxA, maxC, autoPathLimits } };
}

/** the Robot card each bindable setting is edited on. */
function cardOf(key: string, config: RobotConfig): string {
  if (key === "mass" || key === "momentOfInertiaKgM2" || key.startsWith("frame") || key === "trackWidth") return "Chassis";
  if (key.startsWith("bumper")) return "Bumpers";
  if (key === "cof" || key === "wheelRadius" || key === "driveSpeedAt12V") return "Wheels";
  if (key.startsWith("maxAngular")) return "Path limits";
  return config.drivetrainType === "swerve" ? "Modules" : "Drive hardware";
}

const LIMITS = [{ key: "maxV", label: "Max velocity", unit: "m/s" }, { key: "maxA", label: "Max acceleration", unit: "m/s²" },
  { key: "maxC", label: "Max centripetal acceleration", unit: "m/s²" }] as const;
const ANGULAR = { maxAngularVelocityRadS: "maxAngularVelocityRadS", maxAngularAccelerationRadS2: "maxAngularAccelerationRadS2" } as const;

/**
 * The settings an import changed, with their values before and after, as
 * Robot labels them. Limits compare as the planner uses them, so a limit the
 * file states at the value Tempo calculated is no change. A change no listed
 * setting shows reads as one entry, "Other robot settings".
 */
export function configChanges(before: { config: RobotConfig; limits: DefaultPathLimits }, after: { config: RobotConfig; limits: DefaultPathLimits }): ImportChange[] {
  const changes: ImportChange[] = [];
  const moved = (then: number, now: number) => !(Number.isNaN(then) && Number.isNaN(now)) && !(Math.abs(then - now) < 1e-9);
  const shown = (value: number, unit: string) => Number.isFinite(value) ? [measurement(value, unit === "ratio" ? "" : unit)] : "not set";
  // a limit is the team's own when it differs from what Tempo calculates for that robot; otherwise it reads as calculated.
  const own = (value: number, calculated: number) => moved(value, calculated) ? value : NaN;
  const angular = (side: typeof before) => {
    const used = configuredAngularLimits(side.config);
    const calculated = configuredAngularLimits({ ...side.config, autoAngularLimits: { velocity: true, acceleration: true } });
    return { used, own: { maxAngularVelocityRadS: own(used.maxAngularVelocityRadS, calculated.maxAngularVelocityRadS),
      maxAngularAccelerationRadS2: own(used.maxAngularAccelerationRadS2, calculated.maxAngularAccelerationRadS2) } };
  };
  const angularThen = angular(before), angularNow = angular(after);
  for (const field of ROBOT_CONSTANT_FIELDS) {
    const key = ANGULAR[field.key as keyof typeof ANGULAR];
    const then = key ? angularThen.used[key] : field.get(before.config), now = key ? angularNow.used[key] : field.get(after.config);
    if (!moved(then, now) || key && !moved(angularThen.own[key], angularNow.own[key])) continue;
    changes.push({ label: field.label.replace(/ \(all modules\)$/, ""), before: shown(then, field.unit), after: shown(now, field.unit), card: cardOf(field.key, after.config) });
  }
  const limits = (side: typeof before) => {
    const used = defaultPathLimits(side.limits, side.config), calculated = defaultPathLimits({ ...side.limits, autoPathLimits: true }, side.config);
    return { used, own: (key: typeof LIMITS[number]["key"]) => own(used[key], calculated[key]) };
  };
  const limitsThen = limits(before), limitsNow = limits(after);
  for (const limit of LIMITS) {
    if (!moved(limitsThen.used[limit.key], limitsNow.used[limit.key]) || !moved(limitsThen.own(limit.key), limitsNow.own(limit.key))) continue;
    changes.push({ label: limit.label, card: "Path limits", before: shown(limitsThen.used[limit.key], limit.unit), after: shown(limitsNow.used[limit.key], limit.unit) });
  }
  if (!changes.length && JSON.stringify(before.config) !== JSON.stringify(after.config)) {
    changes.push({ label: "Other robot settings", before: "", after: "", card: "Chassis" });
  }
  return changes;
}

/** A change as the one line the cards show, label then old and new value, with `format` turning values into display units. */
export function changeText(change: ImportChange, format: (text: QuantityText) => string): string {
  return change.before === "" ? change.label : `${change.label} ${format(change.before)} → ${format(change.after)}`;
}

/** Records an import and returns its id. A robot setup import shows on the Robot screen. */
export function noteImport(event: Omit<ImportEvent, "id" | "at" | "workspace">): number {
  const id = next++;
  const state = useImportStore.getState();
  useImportStore.setState({ events: { ...state.events, [id]: { ...event, id, at: Date.now(), workspace: workspaceGeneration() } },
    ...(event.source === "config" ? { toast: id, toastResult: null } : {}) });
  return id;
}

/** The import with this id while Undo can still put it back: not undone, in the workspace it changed. */
export function undoableImport(id: number | undefined): ImportEvent | null {
  const event = id === undefined ? undefined : useImportStore.getState().events[id];
  return event && !event.undone && event.workspace === workspaceGeneration() ? event : null;
}

export function markUndone(id: number): void {
  const event = useImportStore.getState().events[id];
  if (event) useImportStore.setState({ events: { ...useImportStore.getState().events, [id]: { ...event, undone: true } } });
}

export function reportToast(result: { text: string; error: boolean }): void {
  useImportStore.setState({ toastResult: result });
}

export function askAgainFor(source: ReadBackSource, text: string): void {
  useImportStore.setState({ askAgain: { ...useImportStore.getState().askAgain, [source]: text } });
}

/** Whether a read-back imports the file's version when both sides changed: My code wins for its file, unless an Undo asked again. */
export function fileWins(source: ReadBackSource, text: string): boolean {
  const settings = useSettingsStore.getState();
  const file = readBackFile(source);
  if (bothChangeOf(useCodeSyncStore.getState(), file, settings.bothChange) !== "code") return false;
  const { [source]: asked, ...rest } = useImportStore.getState().askAgain;
  if (asked === undefined) return true;
  if (asked === text) return false;
  useImportStore.setState({ askAgain: rest });
  return true;
}

// a new workspace forgets what the old one's imports could undo.
useProjectStore.subscribe((state, previous) => {
  if (state.generation === previous.generation) return;
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
});
