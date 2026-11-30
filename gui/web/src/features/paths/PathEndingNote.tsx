// a drive that ends early through the path itself: End when, a time limit or a
// fallback. The path exports them, so every auto that drives it gets them; a
// drive step in an auto can also set its own.
import { useSettingsStore } from "../settings/settingsStore";
import { endingWords } from "../autos/DriveEnding";

/** what the drive to waypoint `index` does to end early, in words, or null when it ends at its waypoint. */
export function pathEndingSummary(w: { until?: string | null; untilSensor?: string | null; timeout?: number | null; failCase?: { timeoutSec: number | null; command: string } | null },
  sensorLabel: (id: string) => string | undefined, simple = useSettingsStore.getState().simpleNames): string | null {
  const sensor = w.untilSensor?.trim();
  return endingWords({
    until: sensor ? sensorLabel(sensor) ?? "a missing sensor" : w.until?.trim() || null,
    seconds: w.timeout ?? w.failCase?.timeoutSec ?? null,
    fallback: w.failCase?.command.trim() || null,
  }, simple);
}
