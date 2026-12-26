import { DEFAULT_LIMITS, calculatedPathLimits, defaultPathLimits, migrateDefaultLimits, type LimitKey, type PathLimitSources } from "../robot/defaultLimits";
import { useRobotStore } from "../robot/robotStore";
import { createQuantizedStore } from "../../units/quantizedStore";
import type { Lang } from "../../planner/types";
import { DEFAULT_COMMANDS_VERSION, DEFAULT_WPILIB_YEAR, asCommandsVersion, asWpilibYear, type CommandsVersion, type WpilibYear } from "../../code/wpilibNames";
import { APP_THEME_ID, applyTheme } from "../../styles/themes";
import { APP_UI_FONT, applyUiFont } from "../../styles/fonts";
import { loadPersisted, persistChecked, save, savePreferences } from "../../workspace/persist";
import { practiceRealm } from "../../workspace/activity";
import { desktopHost, invoke } from "../../platform/tauriBridge";
import { readPreference } from "../../workspace/preferences";
import { placement } from "../robotCode/where";
import { defaultDestinations, legacyDestinations, normalizeDestinations, PIECES, withoutHolders, type RobotCodeSettings } from "../robotCode/destinations";
import { migrateCodeSyncConnections } from "../robotCode/connectionMigration";
import { homesFromLegacy, legacyLiveScope, legacyRecord, legacySettings, migrateLiveScopes, type MigrationContext } from "../robotCode/homeMigration";
import { readBlockClasses } from "../robotCode/homeHolders";
import { readLocalTracking, validTracking, WORKSPACE_TRACKING_FILE, WORKSPACE_TRACKING_KEY } from "../robotCode/writtenFiles";
import { dropLegacyConnections, LEGACY_KEY, liveScopeOf, loadStoredStopped, reloadLiveUpdates, saveLiveUpdates, useCodeSyncStore } from "../sync/syncStore";
import { asRobotUnits, editorUnits, patchUnits, scopedUnits, type DisplayUnits, type RobotUnits, type UnitScope } from "../../units/preferences";

export type FieldFocus = "full" | "alliance";
/** Home shows paths and autos side by side, or each on its own sidebar tab. */
export type HomeLayout = "together" | "tabs";

export interface Settings extends DisplayUnits {
  team: string;
  codebaseDir: string;
  /** the file the autos are written to, relative to codebaseDir; empty while they have none. */
  codebaseFile: string;
  robotCode: RobotCodeSettings;
  defaultLang: Lang;
  /** which WPILib the generated robot code has to compile against; 2027 renamed every package. */
  wpilibYear: WpilibYear;
  /** the command framework a Java robot on WPILib 2027 uses, which the autos' `Command` type follows. */
  commandsVersion: CommandsVersion;
  robotUnits: RobotUnits;
  defaultFieldFocus: FieldFocus;
  homeLayout: HomeLayout;
  showFieldOverlays: boolean;
  showLearn: boolean;
  showDonate: boolean;
  /** the desktop app looks for a newer release once at startup. */
  checkUpdates: boolean;
  /** plain words such as At the same time in place of the Composer and Setlist names, such as Parallel. */
  simpleNames: boolean;
  /** display unit for the pack editor's length fields (field geometry is stored in meters). */
  packEditorUnit: "in" | "m";
  theme: typeof APP_THEME_ID;
  uiFont: typeof APP_UI_FONT;
  origin: "alwaysBlue" | "fieldCenter";
  fieldLen: number; fieldWid: number;
  maxV: number; maxA: number; maxC: number;
  autoPathLimits: boolean | PathLimitSources;
  /** first-run guided tour shown once; set true after the user sees/skips it. */
  tourSeen: boolean;
  /** what Tempo wrote to the robot project is kept with the workspace instead of on this computer. */
  newCodeTracking: boolean;
  /** when the robot code and Tempo both change a definition: stop and ask, or import the code's version (My code wins). */
  bothChange: "ask" | "code";
}

/**
 * The robot folder settings named before a new install started with none. Every
 * desktop command refuses a folder that is not a full path, so it never named a
 * project Tempo read, and a stored copy of it loads as no folder.
 */
const PLACEHOLDER_CODEBASE_DIR = "~/FRC/RobotCode-2026/src/main/java";

const DEFAULTS: Settings = {
  team: "10219",
  codebaseDir: "",
  codebaseFile: "",
  robotCode: defaultDestinations(),
  defaultLang: "java",
  wpilibYear: DEFAULT_WPILIB_YEAR,
  commandsVersion: DEFAULT_COMMANDS_VERSION,
  units: "m",
  robotUnits: "editor",
  massUnit: "kg",
  angularUnit: "rad",
  speedUnit: undefined,
  accelerationUnit: undefined,
  defaultFieldFocus: "full",
  homeLayout: "together",
  showFieldOverlays: true,
  showLearn: true,
  showDonate: true,
  checkUpdates: true,
  simpleNames: false,
  packEditorUnit: "m",
  theme: APP_THEME_ID,
  uiFont: APP_UI_FONT,
  origin: "alwaysBlue",
  fieldLen: 16.541, fieldWid: 8.069,
  maxV: DEFAULT_LIMITS.maxV, maxA: DEFAULT_LIMITS.maxA, maxC: DEFAULT_LIMITS.maxC,
  autoPathLimits: { maxV: true, maxA: true, maxC: true },
  tourSeen: false,
  newCodeTracking: false,
  bothChange: "ask",
};

const KEY = "tempo.settings.v2";
const FILE = "tempo-settings-v2.json";

interface SettingsState extends Settings {
  hydrated: boolean;
  update: (patch: Partial<Settings>) => void;
  updateUnits: (scope: UnitScope, patch: Partial<DisplayUnits>) => void;
  setRobotUnitsLinked: (linked: boolean) => void;
  hydrate: () => Promise<void>;
}

function pick(s: Settings): Settings {
  const { team, codebaseDir, codebaseFile, defaultLang, wpilibYear, units, robotUnits, massUnit, angularUnit, defaultFieldFocus, homeLayout, showFieldOverlays, showLearn, showDonate, checkUpdates, simpleNames, packEditorUnit, theme, uiFont, origin, fieldLen, fieldWid, maxV, maxA, maxC, autoPathLimits, tourSeen, newCodeTracking, bothChange } = s;
  return { team, codebaseDir, codebaseFile, robotCode: s.robotCode, defaultLang, wpilibYear, commandsVersion: s.commandsVersion, units, robotUnits, massUnit, angularUnit, speedUnit: s.speedUnit, accelerationUnit: s.accelerationUnit, defaultFieldFocus, homeLayout, showFieldOverlays, showLearn, showDonate, checkUpdates, simpleNames, packEditorUnit, theme, uiFont, origin, fieldLen, fieldWid, maxV, maxA, maxC, autoPathLimits, tourSeen, newCodeTracking, bothChange };
}

/** Display edits preserve the settings snapshot owned by the suspended workspace. */
export function persistDisplayPreferences(snapshot: Settings): void {
  const { units, angularUnit, massUnit, speedUnit, accelerationUnit, robotUnits, simpleNames, packEditorUnit } = useSettingsStore.getState();
  savePreferences(KEY, FILE, { ...pick(snapshot), units, angularUnit, massUnit, speedUnit, accelerationUnit, robotUnits, simpleNames, packEditorUnit });
}

function asFieldFocus(value: unknown): FieldFocus {
  return value === "alliance" ? "alliance" : "full";
}

function asHomeLayout(value: unknown): HomeLayout {
  return value === "tabs" ? "tabs" : "together";
}

export const useSettingsStore = createQuantizedStore<SettingsState>(["fieldLen", "fieldWid", "maxV", "maxA", "maxC"], (set, get) => ({
  ...DEFAULTS,
  hydrated: false,
  updateUnits: (scope, patch) => {
    const state = get();
    const preferences = patchUnits(scopedUnits(state, scope), patch, scope);
    state.update(scope === "robot" ? { robotUnits: preferences } : preferences);
  },
  setRobotUnitsLinked: (linked) => get().update({ robotUnits: linked ? "editor" : scopedUnits(get(), "robot") }),
  update: (patch) => {
    const next: Partial<Settings> = { ...patch };
    if (practiceRealm()) {
      for (const key of ["units", "angularUnit", "massUnit", "speedUnit", "accelerationUnit", "robotUnits", "simpleNames", "packEditorUnit"] as const)
        delete next[key];
    }
    const keys: LimitKey[] = ["maxV", "maxA", "maxC"];
    if (patch.autoPathLimits !== undefined || keys.some((key) => patch[key] != null)) {
      const previous = calculatedPathLimits(get().autoPathLimits);
      const sources = calculatedPathLimits(patch.autoPathLimits ?? get().autoPathLimits);
      const values = defaultPathLimits(get(), useRobotStore.getState().config);
      for (const key of keys) {
        if (patch[key] != null && patch.autoPathLimits === undefined) sources[key] = false;
        if (previous[key] && !sources[key] && patch[key] == null) next[key] = values[key];
      }
      next.autoPathLimits = sources;
    }
    if (next.team !== undefined) next.team = next.team.replace(/[^0-9]/g, "");
    const preferences = patchUnits(editorUnits(get()), next);
    Object.assign(next, preferences);
    if ("robotUnits" in next) next.robotUnits = asRobotUnits(next.robotUnits, preferences);
    if ("defaultFieldFocus" in next) next.defaultFieldFocus = asFieldFocus(next.defaultFieldFocus);
    if ("homeLayout" in next) next.homeLayout = asHomeLayout(next.homeLayout);
    if ("showLearn" in next) next.showLearn = next.showLearn !== false;
    if ("showDonate" in next) next.showDonate = next.showDonate !== false;
    if ("checkUpdates" in next) next.checkUpdates = next.checkUpdates !== false;
    if ("simpleNames" in next) next.simpleNames = next.simpleNames === true;
    if ("newCodeTracking" in next) next.newCodeTracking = next.newCodeTracking === true;
    if ("bothChange" in next) next.bothChange = next.bothChange === "code" ? "code" : "ask";
    if ("commandsVersion" in next) next.commandsVersion = asCommandsVersion(next.commandsVersion);
    if ("showFieldOverlays" in next) next.showFieldOverlays = next.showFieldOverlays !== false;
    // the class a block home stores is the one this project's file declares.
    if (next.codebaseDir !== undefined && next.codebaseDir !== get().codebaseDir) {
      const kept = withoutHolders(next.robotCode ?? get().robotCode);
      if (kept !== get().robotCode) next.robotCode = kept;
    }
    if (next.defaultLang !== undefined || next.robotCode !== undefined) {
      const language = next.defaultLang ?? get().defaultLang;
      next.codebaseFile = placement("autos", language, (next.robotCode ?? get().robotCode)[language])?.path ?? "";
    }
    set({ ...next, theme: APP_THEME_ID, uiFont: APP_UI_FONT });
    applyTheme();
    applyUiFont();
    save(KEY, FILE, pick(get()));
  },
  hydrate: async () => {
    if (practiceRealm()) { set({ hydrated: true }); return; }
    const stored = await loadPersisted<Partial<Settings>>(KEY, FILE);
    if (practiceRealm()) { set({ hydrated: true }); return; }
    if (stored?.codebaseDir === PLACEHOLDER_CODEBASE_DIR) stored.codebaseDir = "";
    const preferences = editorUnits({ ...DEFAULTS, ...stored });
    let connections: unknown;
    try { connections = JSON.parse(readPreference(LEGACY_KEY) ?? "{}"); } catch { connections = {}; }
    const dir = stored?.codebaseDir ?? DEFAULTS.codebaseDir, language = stored?.defaultLang ?? DEFAULTS.defaultLang;
    // destinations stored before pieces had homes, or older connections still to move onto them.
    const legacy = stored != null && (legacyDestinations(stored.robotCode) || stored.robotCode == null) || readPreference(LEGACY_KEY) !== null;
    let migration: { robotCode: RobotCodeSettings; migrated: boolean };
    let records: MigrationContext | undefined;
    if (legacy) {
      const moved = migrateCodeSyncConnections(legacySettings(stored?.robotCode, language, stored?.codebaseFile, connections), dir, language);
      const workspace = validTracking(await loadPersisted<unknown>(WORKSPACE_TRACKING_KEY, WORKSPACE_TRACKING_FILE).catch(() => null));
      if (practiceRealm()) { set({ hydrated: true }); return; }
      const sync = useCodeSyncStore.getState();
      records = { codebaseDir: dir, lang: language, local: readLocalTracking(), workspace, stopped: loadStoredStopped() };
      const robotCode = homesFromLegacy(moved.robotCode, records);
      // Live update keeps running for each file whose home is the file it was turned on for.
      const files = migrateLiveScopes(sync.live, legacyLiveScope(dir, language, moved.robotCode[language]), liveScopeOf(dir, language, robotCode[language]));
      // a piece left with no file has no Live update to keep.
      for (const piece of PIECES) if (!robotCode[language].homes[piece]) delete files[piece];
      saveLiveUpdates({ master: sync.master, files });
      reloadLiveUpdates();
      migration = { robotCode, migrated: moved.migrated };
    } else migration = { robotCode: normalizeDestinations(stored?.robotCode), migrated: false };
    // the browser build has no robot project: every piece is shown to copy, whatever files stored settings name.
    if (!desktopHost()) for (const lang of ["java", "python", "cpp"] as const) migration.robotCode[lang] = { ...migration.robotCode[lang], homes: {} };
    else {
      // a block home that records no class gets it from its file, read once; homes made from legacy destinations record none.
      const context = records;
      migration.robotCode = await readBlockClasses(migration.robotCode, dir, (root, path) => invoke<unknown>("read_code_file", { root, path }),
        context && ((lang, home) => legacyRecord("autos", lang, home.path, context)?.slices?.find((slice) => slice.id === "autos")?.text));
      if (practiceRealm()) { set({ hydrated: true }); return; }
    }
    const robot = useRobotStore.getState();
    const limits = stored || robot.hadStoredConfig
      ? migrateDefaultLimits(stored ?? {}, robot.config)
      : { ...DEFAULT_LIMITS, autoPathLimits: calculatedPathLimits(true) };
    set({
      ...DEFAULTS,
      ...stored,
      robotCode: migration.robotCode,
      codebaseFile: placement("autos", language, migration.robotCode[language])?.path ?? "",
      ...limits,
      theme: APP_THEME_ID,
      uiFont: APP_UI_FONT,
      // Unsupported saved WPILib years use a supported code-generation target.
      wpilibYear: asWpilibYear(stored?.wpilibYear),
      commandsVersion: asCommandsVersion(stored?.commandsVersion),
      ...preferences,
      robotUnits: asRobotUnits(stored?.robotUnits, preferences),
      defaultFieldFocus: asFieldFocus(stored?.defaultFieldFocus),
      homeLayout: asHomeLayout(stored?.homeLayout),
      showFieldOverlays: stored?.showFieldOverlays !== false,
      showLearn: stored?.showLearn !== false,
      showDonate: stored?.showDonate !== false,
      checkUpdates: stored?.checkUpdates !== false,
      simpleNames: stored?.simpleNames === true,
      newCodeTracking: stored?.newCodeTracking === true,
      bothChange: stored?.bothChange === "code" ? "code" : "ask",
    });
    applyTheme();
    applyUiFont();
    set({ theme: APP_THEME_ID, hydrated: true });
    if (!migration.migrated) { save(KEY, FILE, pick(get())); return; }
    // the old connections are forgotten only once the destinations they moved into are saved.
    try {
      await persistChecked(KEY, FILE, pick(get()));
      dropLegacyConnections();
    } catch { /* the next start migrates again. */ }
  },
}));

/** the pack editor's active length display unit ("m" | "in"). */
export const usePackEditorUnit = (): "in" | "m" => useSettingsStore((s) => s.units);
