import { useSettingsStore, type Settings } from "../features/settings/settingsStore";
import { asRobotUnits, editorUnits, patchUnits } from "../units/preferences";

type PracticePreferences = Pick<Settings, "simpleNames" | "units" | "angularUnit" | "massUnit" | "speedUnit" | "accelerationUnit" | "robotUnits">;

/** Practice starts with the workspace's display preferences before any lesson is seeded. */
export function practicePreferencesQuery(preferences: PracticePreferences): string {
  return new URLSearchParams({ names: preferences.simpleNames ? "simple" : "code", lengthUnit: preferences.units,
    robotUnits: JSON.stringify(preferences.robotUnits), angleUnit: preferences.angularUnit, massUnit: preferences.massUnit,
    speedUnit: preferences.speedUnit ?? "", accelerationUnit: preferences.accelerationUnit ?? "" }).toString();
}

export function applyPracticePreferences(search: string): void {
  const params = new URLSearchParams(search);
  const names = params.get("names"), units = params.get("lengthUnit"), angularUnit = params.get("angleUnit"), massUnit = params.get("massUnit");
  const speedUnit = params.get("speedUnit"), accelerationUnit = params.get("accelerationUnit");
  const preferences = patchUnits(editorUnits(useSettingsStore.getState()), {
    ...(units === "m" || units === "in" ? { units } : {}),
    ...(angularUnit === "deg" || angularUnit === "rad" ? { angularUnit } : {}),
    ...(massUnit === "kg" || massUnit === "lb" ? { massUnit } : {}),
    ...(speedUnit === "ft/s" || speedUnit === "m/s" || speedUnit === "" || speedUnit === null && (units === "in" || units === "m") ? { speedUnit: speedUnit || undefined } : {}),
    ...(accelerationUnit === "ft/s²" || accelerationUnit === "m/s²" || accelerationUnit === "" || accelerationUnit === null && (units === "in" || units === "m") ? { accelerationUnit: accelerationUnit || undefined } : {}),
  });
  let robotUnits = useSettingsStore.getState().robotUnits;
  try {
    const value: unknown = JSON.parse(params.get("robotUnits") ?? "null");
    if (value === "editor" || value && typeof value === "object" && "units" in value && (value.units === "in" || value.units === "m"))
      robotUnits = asRobotUnits(value, preferences);
  } catch { /* Malformed preferences leave the current robot unit set intact. */ }
  useSettingsStore.setState({ ...preferences, robotUnits, packEditorUnit: preferences.units,
    ...(names === "simple" || names === "code" ? { simpleNames: names === "simple" } : {}),
  });
}

/** The parent supplies current preferences before seeding and throughout practice. */
export function followPracticePreferences(): { ready: Promise<void>; dispose: () => void } {
  if (window.parent === window) {
    applyPracticePreferences(location.search);
    return { ready: Promise.resolve(), dispose: () => {} };
  }
  let received!: () => void;
  const ready = new Promise<void>((resolve) => { received = resolve; });
  const receive = (event: MessageEvent) => {
    if (event.origin !== location.origin || event.source !== window.parent || event.data?.version !== 1
      || event.data.type !== "tempo-practice-preferences" || typeof event.data.preferences !== "string") return;
    applyPracticePreferences(event.data.preferences);
    received();
  };
  window.addEventListener("message", receive);
  window.parent.postMessage({ type: "tempo-practice-preferences-request", version: 1 }, location.origin);
  return { ready, dispose: () => window.removeEventListener("message", receive) };
}
