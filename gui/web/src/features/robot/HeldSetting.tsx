import { useSettingsStore } from "../settings/settingsStore";
import type { RobotConfig } from "./robotStore";
import { heldSettings } from "./tuning";

/** The settings the team's code owns on the project's language. */
export function useHeldSettings(cfg: RobotConfig): ReadonlySet<string> {
  const lang = useSettingsStore((state) => state.defaultLang);
  return heldSettings(cfg.keptCode, cfg.writtenCode, lang);
}

/** Stands in for a setting's control while the team's code owns its value. */
export function HeldValue({ label }: { label: string }) {
  return <span className="robot-config__held" role="note" aria-label={`${label} is set in code`}>Set in code</span>;
}
