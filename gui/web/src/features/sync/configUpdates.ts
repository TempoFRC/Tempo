import { persistChecked } from "../../workspace/persist";
import { practiceRealm } from "../../workspace/activity";
import { enqueueBindingsPersistence } from "../bindings/bindingsStore";
import { ROBOT_FILE, ROBOT_KEY, useRobotStore, type RobotConfig } from "../robot/robotStore";
import { importedPathLimits, type DefaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore, type Settings } from "../settings/settingsStore";
import type { DiscoveredRobotConfig } from "./configSource";
import { StaleImportError } from "./staleImport";
import { quantizeDocument } from "../../units/documentPrecision";

function settingsData(settings: Settings): Settings {
  return Object.fromEntries(Object.entries(settings).filter(([key, value]) => key !== "hydrated" && typeof value !== "function")) as unknown as Settings;
}

export async function applyImportedConfig(incoming: DiscoveredRobotConfig, stillCurrent: () => boolean): Promise<void> {
  incoming = quantizeDocument(incoming);
  const settings = useSettingsStore.getState();
  return saveConfig(incoming.config, importedPathLimits(incoming.defaults, settings, incoming.config, incoming.heldLimits), stillCurrent);
}

/** Puts back a robot configuration and the default path limits it had, as Undo of an import does. */
export async function restoreConfig(config: RobotConfig, limits: DefaultPathLimits, stillCurrent: () => boolean): Promise<void> {
  return saveConfig(config, limits, stillCurrent);
}

/**
 * Saves a robot configuration and its default path limits, then shows them.
 * When saving fails, or the workspace changes meanwhile, what is shown now is
 * saved back and nothing changes.
 */
async function saveConfig(config: RobotConfig, defaults: DefaultPathLimits, stillCurrent: () => boolean): Promise<void> {
  return enqueueBindingsPersistence(async () => {
    const robot = useRobotStore.getState().config;
    const settings = useSettingsStore.getState();
    const ready = () => stillCurrent() && useRobotStore.getState().config === robot && useSettingsStore.getState() === settings;
    if (!ready()) throw new StaleImportError("The workspace changed before robot configuration could be imported.");
    // practice keeps its robot and settings in memory; a lesson's robot files still import into them.
    if (!practiceRealm()) try {
      await persistChecked(ROBOT_KEY, ROBOT_FILE, config);
      await persistChecked("tempo.settings.v2", "tempo-settings-v2.json", settingsData({ ...settings, ...defaults }));
      if (!ready()) throw new StaleImportError("The workspace changed while robot configuration was being saved.");
    } catch (error) {
      try {
        let current;
        do {
          current = useRobotStore.getState().config;
          await persistChecked(ROBOT_KEY, ROBOT_FILE, current);
        } while (current !== useRobotStore.getState().config);
        let latest;
        do {
          latest = useSettingsStore.getState();
          await persistChecked("tempo.settings.v2", "tempo-settings-v2.json", settingsData(latest));
        } while (latest !== useSettingsStore.getState());
      } catch (restoreError) { throw new Error(`${String(error)} Configuration recovery failed: ${String(restoreError)}`); }
      throw error;
    }
    useRobotStore.setState({ config });
    useSettingsStore.setState(defaults);
  });
}
