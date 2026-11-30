import type { UnitPreferences } from "../units/measurements";
import type { DisplayUnits, RobotUnits } from "../units/preferences";

export const UNIT_CHOICES: DisplayUnits[] = (["m", "in"] as const).flatMap((units) =>
  (["deg", "rad"] as const).flatMap((angularUnit) => (["kg", "lb"] as const).map((massUnit) => ({ units, angularUnit, massUnit }))));
export const ROBOT_UNIT_CHOICES: RobotUnits[] = ["editor", ...UNIT_CHOICES];
export const UNIT_PAIRS = UNIT_CHOICES.flatMap((editor) => ROBOT_UNIT_CHOICES.map((robotUnits) => ({ ...editor, robotUnits })));
export const ALL_UNIT_CHOICES: DisplayUnits[] = UNIT_CHOICES.flatMap((preferences) => (["ft/s", "m/s"] as const).flatMap((speedUnit) =>
  (["ft/s²", "m/s²"] as const).map((accelerationUnit) => ({ ...preferences, speedUnit, accelerationUnit }))));
export const INERTIA_UNITS = ["kg·m²", "lb·ft²", "lb·in²"] as const;
export const ALL_ROBOT_UNIT_CHOICES = ALL_UNIT_CHOICES.flatMap((preferences) => INERTIA_UNITS.map((inertiaUnit) => ({ ...preferences, inertiaUnit })));
export const ALL_UNIT_PAIRS = ALL_UNIT_CHOICES.flatMap((editor) => (["editor", ...ALL_ROBOT_UNIT_CHOICES] as RobotUnits[])
  .map((robotUnits) => ({ ...editor, robotUnits })));

export function expectedRobotUnits(preferences: DisplayUnits): DisplayUnits {
  return { ...preferences, inertiaUnit: preferences.inertiaUnit ?? "kg·m²" };
}

export const INERTIA_FACTORS = { "kg·m²": 1, "lb·ft²": 0.45359237 * 0.3048 ** 2, "lb·in²": 0.45359237 * 0.0254 ** 2 };

/** Each independent unit set runs against a different set in the other scope. */
export const SCOPED_UNIT_CHOICES = [
  ...ALL_UNIT_CHOICES.map((preferences) => ({ ...preferences, robotUnits: "editor" as RobotUnits })),
  ...ALL_ROBOT_UNIT_CHOICES.map((robotUnits, index) => ({ ...ALL_UNIT_CHOICES[31 - index % 32], robotUnits })),
];

/** Each draft carries an independent value oracle in the entered unit. */
export function randomDrafts(seed = 0x196421, count = 32): { text: string; value: number | null }[] {
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed; };
  const drafts = ["", " ", "-", "+", ".", ",", "100,", "1.2.3", "1 2", "1e", "1e309", "Infinity", "12junk", "2+", "1/0"]
    .map((text) => ({ text, value: null as number | null }));
  drafts.push({ text: "100.", value: 100 });
  for (let i = 0; i < count; i++) {
    const n = (random() % 10000) + 1;
    const variants = [
      { text: `${n}.`, value: n }, { text: ` +${n}. `, value: n },
      { text: `-${n}.25`, value: -n - 0.25 }, { text: `  ${n}  `, value: n },
      { text: `${n},25`, value: null }, { text: `${n}.-`, value: null },
      { text: `${n}.5.`, value: null }, { text: `${n} in 2025`, value: null },
    ];
    drafts.push(variants[random() % variants.length]);
  }
  return drafts;
}

export function canonicalFactor(source: string, preferences: UnitPreferences): number {
  if (source === "kg·m²" && preferences.inertiaUnit) return INERTIA_FACTORS[preferences.inertiaUnit];
  if (source === "kg·m²") return (preferences.massUnit === "lb" ? 0.45359237 : 1) * (preferences.units === "in" ? 0.0254 ** 2 : 1);
  if (source === "kg") return preferences.massUnit === "lb" ? 0.45359237 : 1;
  if (source === "m/s" || source === "m/s²") return selectedUnit(source, preferences).startsWith("ft") ? 0.3048 : 1;
  if (source.startsWith("m")) return preferences.units === "in" ? 0.0254 : 1;
  if (source.startsWith("rad")) return preferences.angularUnit === "deg" ? Math.PI / 180 : 1;
  return preferences.angularUnit === "rad" ? 180 / Math.PI : 1;
}

export function selectedUnit(source: string, preferences: UnitPreferences): string {
  if (source === "kg·m²" && preferences.inertiaUnit) return preferences.inertiaUnit;
  if (source === "m/s") return preferences.speedUnit ?? (preferences.units === "in" ? "ft/s" : "m/s");
  if (source === "m/s²") return preferences.accelerationUnit ?? (preferences.units === "in" ? "ft/s²" : "m/s²");
  return source.replace(/m|deg|rad|°|kg/g, (atom) => atom === "m" ? preferences.units
    : atom === "kg" ? preferences.massUnit ?? "kg" : preferences.angularUnit === "deg" ? "°" : "rad");
}
