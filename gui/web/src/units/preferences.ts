import type { UnitPreferences } from "./measurements";

export type DisplayUnits = UnitPreferences & { massUnit: "kg" | "lb" };
export type RobotUnits = "editor" | DisplayUnits;
export type UnitScope = "editor" | "robot";

export function editorUnits(settings: Partial<UnitPreferences>): DisplayUnits {
  return {
    units: settings.units === "in" ? "in" : "m",
    massUnit: settings.massUnit === "lb" ? "lb" : "kg",
    angularUnit: settings.angularUnit === "deg" ? "deg" : "rad",
    speedUnit: settings.speedUnit === "ft/s" || settings.speedUnit === "m/s" ? settings.speedUnit : undefined,
    accelerationUnit: settings.accelerationUnit === "ft/s²" || settings.accelerationUnit === "m/s²" ? settings.accelerationUnit : undefined,
  };
}

export function scopedUnits(settings: UnitPreferences & { robotUnits: RobotUnits }, scope: UnitScope): DisplayUnits {
  if (scope === "editor") return editorUnits(settings);
  return robotDisplayUnits(settings.robotUnits === "editor" ? editorUnits(settings) : settings.robotUnits);
}

function robotDisplayUnits(preferences: DisplayUnits): DisplayUnits {
  const inertiaUnit = preferences.inertiaUnit;
  return { ...editorUnits(preferences), inertiaUnit: inertiaUnit === "kg·m²" || inertiaUnit === "lb·ft²" || inertiaUnit === "lb·in²"
    ? inertiaUnit : "kg·m²" };
}

export function asRobotUnits(value: unknown, editor: DisplayUnits): RobotUnits {
  if (value === "metric" || value === "imperial") return robotDisplayUnits({ ...editor, units: value === "metric" ? "m" : "in", speedUnit: undefined, accelerationUnit: undefined });
  if (!value || typeof value !== "object" || Array.isArray(value)
    || !["units", "massUnit", "angularUnit", "speedUnit", "accelerationUnit", "inertiaUnit"].some((key) => key in value)) return "editor";
  const stored = value as Partial<DisplayUnits>;
  return robotDisplayUnits({ ...editorUnits(stored), inertiaUnit: stored.inertiaUnit });
}

/** Explicit choices survive length changes; unset rates follow the length system. */
export function patchUnits(current: DisplayUnits, patch: Partial<DisplayUnits>, scope: UnitScope = "editor"): DisplayUnits {
  const preferences = { ...current, ...patch };
  return scope === "robot" ? robotDisplayUnits(preferences) : editorUnits(preferences);
}
