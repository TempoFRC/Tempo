import { buildWorkspace, parseWorkspace, type WorkspaceBundle } from "../workspace/workspace";
import { useProjectStore, type PathProject, type AutoProject } from "../workspace/projectStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { usePackStore, defaultFieldImage } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useBindingEditorStore } from "../features/bindings/bindingEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../features/robot/robotStore";
import { useSettingsStore, type Settings } from "../features/settings/settingsStore";
import { defaultDestinations, normalizeDestinations } from "../features/robotCode/destinations";
import { readOverrides, useKeybindStore, type Overrides } from "../features/keybinds/keybindStore";
import { readStored, useColorStore, type StoredColors } from "../features/colors/colorStore";
import { currentPracticeFolder, practiceRealm } from "../workspace/activity";
import { resetPracticePreferences } from "../workspace/preferences";
import rebuiltPack from "./practice-pack.toml?raw";
import { decodeForms, practiceForms, type PracticeForms } from "./formDrafts";
import { PROJECT_PREFERENCES, ROBOT_PROJECT_LESSON } from "./practiceProject";

export const PRACTICE_PACK = "practice-rebuilt-2026";
export const PRACTICE_AUTO = "tutorial-auto";
export const RETURN_PATH = "tutorial-return";
/** the names the practice workspace gives its auto and its return path, which lessons say. */
export const PRACTICE_AUTO_NAME = "Practice auto";
export const RETURN_PATH_NAME = "Return run";
export const NESTED_AUTO_NAME = "Stow sequence";
export const practiceSettingKeys = ["defaultLang", "wpilibYear", "defaultFieldFocus", "homeLayout",
  "showFieldOverlays", "showLearn", "showDonate", "team", "maxV", "maxA", "maxC", "autoPathLimits",
  "codebaseDir", "codebaseFile", "robotCode"] as const;
type PracticeSettings = Pick<Settings, typeof practiceSettingKeys[number]>;
export interface PracticeWorkspace {
  bundle: WorkspaceBundle;
  activePackId: string | null;
  settings: PracticeSettings;
  colors: StoredColors;
  keybinds: Overrides;
  forms?: PracticeForms;
}

export function seedPractice(path: PathProject, lesson: string): void {
  if (!practiceRealm()) throw new Error("Practice workspace requires a practice realm.");
  // Unit and naming preferences belong to the parent, independent of lesson state.
  const { simpleNames, units, angularUnit, massUnit, speedUnit, accelerationUnit, robotUnits } = useSettingsStore.getState();
  // Written robot files outlive a step's Back, so their records do too while the practice project exists.
  resetPracticePreferences(lesson === ROBOT_PROJECT_LESSON && currentPracticeFolder() ? PROJECT_PREFERENCES : []);
  practiceForms.setState({}, true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  usePoseEditorStore.setState({ selectedId: null, hoverId: null });
  useBindingEditorStore.getState().finish();
  usePoseStore.setState({ poses: {}, hydrated: true });
  useColorStore.setState({ customs: [], newerFile: false, hydrated: true });
  useColorStore.getState().choose("default");
  useKeybindStore.setState({ overrides: {}, newerFile: false, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), hydrated: true, units, angularUnit, massUnit, speedUnit, accelerationUnit, robotUnits, packEditorUnit: units,
    defaultLang: "java", defaultFieldFocus: "full", showFieldOverlays: true, simpleNames, codebaseDir: "", codebaseFile: "", team: "",
    robotCode: defaultDestinations(),
    wpilibYear: "2026", maxV: 4.5, maxA: 6, maxC: 8.1, autoPathLimits: { maxV: false, maxA: false, maxC: false } });
  const pack = { id: PRACTICE_PACK, toml: rebuiltPack, createdAt: 0, updatedAt: 0, fieldImage: defaultFieldImage(16.541, 8.0693) };
  usePackStore.setState({ packs: { [pack.id]: pack }, activePackId: pack.id, hydrated: true });
  useBindingsStore.setState({ hydrated: true, migrationError: null, recoveryRequired: false, replacementPending: false, bindings: { version: 1,
    sensors: [{ id: "practice-piece", label: "Has piece", codeRefs: { java: "hasPiece", python: "has_piece", cpp: "HasPiece" } }],
    commands: ["Collect", "Stow"].map((label) => ({ id: `practice-${label.toLowerCase()}`, label, name: label,
      driveOwnership: "none" as const, effect: { kind: "none" as const },
      codeRefs: { java: label.toLowerCase(), python: label.toLowerCase(), cpp: `make${label}` } })) } });
  const returning: PathProject = { ...structuredClone(path), id: RETURN_PATH, name: RETURN_PATH_NAME, codeName: undefined,
    waypoints: [{ id: "return-start", x: 9.5, y: 6, heading: { fixedRad: 0 } },
      { id: "return-end", x: 11, y: 6, heading: "any" }], rotTargets: [], constraintZones: [] };
  const auto: AutoProject = { id: PRACTICE_AUTO, name: PRACTICE_AUTO_NAME, createdAt: 0, updatedAt: 0, origin: "blue", resetOdometry: true,
    root: { id: "practice-root", kind: "group", type: "sequence", children: [
      { id: "practice-drive", kind: "composer", composerId: path.id },
      { id: "practice-wait", kind: "wait", seconds: 0.5 },
      { id: "practice-run", kind: "command", commandId: "practice-collect", estDurationS: 0.5 },
      { id: "practice-return", kind: "composer", composerId: lesson === "autos" ? path.id : RETURN_PATH },
    ] } };
  if (lesson === "auto-control") auto.root.children.splice(1, 2,
    { id: "practice-group", kind: "group", type: "sequence", children: [
      { id: "group-wait", kind: "wait", seconds: 1 }, { id: "group-command", kind: "command", commandId: "practice-stow", estDurationS: 2 } ] },
    { id: "practice-check", kind: "check", condition: { kind: "matchTime", seconds: 10 },
      yes: { id: "check-run", kind: "command", commandId: "practice-collect", estDurationS: 0.5 }, no: null },
    { id: "practice-nested", kind: "setlist", setlistId: "tutorial-wait-sequence" });
  const nested: AutoProject = { id: "tutorial-nested", name: NESTED_AUTO_NAME, createdAt: 0, updatedAt: 0,
    root: { id: "nested-root", kind: "group", type: "sequence", children: [{ id: "nested-stow", kind: "command", commandId: "practice-stow", estDurationS: 0.5 }] } };
  const waiting: AutoProject = { id: "tutorial-wait-sequence", name: "Wait sequence", createdAt: 0, updatedAt: 0,
    root: { id: "nested-wait-root", kind: "group", type: "sequence", children: [{ id: "nested-wait", kind: "wait", seconds: 0.5 }] } };
  useProjectStore.setState({ paths: { [path.id]: path, [returning.id]: returning }, autos: { [auto.id]: auto, [nested.id]: nested,
    ...(lesson === "auto-control" ? { [waiting.id]: waiting } : {}) },
    folders: { paths: [], autos: [] }, hydrated: true });
}

/** Pending editor documents belong in the same checkpoint as their supporting stores. */
export function capturePractice(): PracticeWorkspace {
  const bundle = buildWorkspace(0);
  const path = useEditorStore.getState().currentProject(), auto = useAutoEditorStore.getState().auto;
  if (path && bundle.paths[path.id]) bundle.paths[path.id] = path;
  if (auto && bundle.autos[auto.id]) bundle.autos[auto.id] = auto;
  const pack = usePackEditorStore.getState();
  if (pack.id && bundle.packs[pack.id]) bundle.packs = { ...bundle.packs,
    [pack.id]: { ...bundle.packs[pack.id], toml: pack.toml, fieldImage: pack.fieldImage, tags: pack.tags } };
  bundle.paths = Object.fromEntries(Object.entries(bundle.paths).map(([id, p]) => [id, { ...p, thumb: null }]));
  const settings = Object.fromEntries(practiceSettingKeys.map((key) => [key, useSettingsStore.getState()[key]])) as PracticeSettings;
  const { active, customs } = useColorStore.getState();
  return { bundle, activePackId: usePackStore.getState().activePackId, settings,
    colors: { version: 1, active, customs }, keybinds: useKeybindStore.getState().overrides, forms: practiceForms.getState() };
}

export function decodePractice(value: unknown): PracticeWorkspace | undefined {
  if (!value || typeof value !== "object") return undefined;
  const raw = value as PracticeWorkspace;
  const parsed = parseWorkspace(JSON.stringify(raw.bundle));
  if (!parsed.ok || !raw.settings || !parsed.bundle.paths["tutorial-route"]) return undefined;
  // a practice workspace starts with no robot folder, as seedPractice leaves it.
  const initial = { ...useSettingsStore.getInitialState(), codebaseDir: "", codebaseFile: "" };
  const settings = Object.fromEntries(practiceSettingKeys.map((key) => [key, initial[key]])) as PracticeSettings;
  for (const key of practiceSettingKeys) {
    const v = raw.settings[key];
    if (typeof v === typeof initial[key]) Object.assign(settings, { [key]: v });
  }
  // a workspace stored with a package and class names per piece holds no homes, so its pieces have no files.
  settings.robotCode = normalizeDestinations(raw.settings.robotCode);
  if (!["java", "python", "cpp"].includes(settings.defaultLang)
    || !["2026", "2027"].includes(settings.wpilibYear)) return undefined;
  return { bundle: parsed.bundle, settings, forms: decodeForms(raw.forms),
    activePackId: raw.activePackId && parsed.bundle.packs[raw.activePackId] ? raw.activePackId : null,
    colors: { version: 1, ...readStored(raw.colors) }, keybinds: readOverrides({ version: 1, bindings: raw.keybinds }) };
}

export function restorePractice(snapshot: PracticeWorkspace): void {
  if (!practiceRealm()) throw new Error("Practice workspace requires a practice realm.");
  const { bundle } = snapshot;
  practiceForms.setState(decodeForms(snapshot.forms), true);
  useProjectStore.setState({ paths: bundle.paths, autos: bundle.autos, folders: bundle.folders ?? { paths: [], autos: [] } });
  useRobotStore.setState({ config: bundle.robot });
  usePackStore.setState({ packs: bundle.packs, activePackId: snapshot.activePackId });
  useBindingsStore.setState({ bindings: bundle.bindings! });
  usePoseStore.setState({ poses: bundle.poses ?? {} });
  useSettingsStore.setState(Object.fromEntries(practiceSettingKeys.map((key) => [key, snapshot.settings[key]])));
  useKeybindStore.setState({ overrides: snapshot.keybinds });
  useColorStore.setState({ customs: snapshot.colors.customs });
  useColorStore.getState().choose(snapshot.colors.active);
}

export const practiceStamp = () => JSON.stringify(capturePractice(), (key, value) =>
  ["exportedAt", "createdAt", "updatedAt", "thumb", "forms"].includes(key) ? undefined : value);
