// the colours a theme names: what each one marks, and the presets. Every
// colour the editor shows reads from the active theme (theme.ts), either one
// of these or one derived from them.
import type { Vision } from "./vision";

export type ColorName =
  | "trajectory" | "robot" | "success" | "obstacle" | "command" | "rotation" | "selection"
  | "step1" | "step2" | "step3" | "step4" | "stepNeutral"
  | "allianceBlue" | "allianceRed"
  | "pathStart" | "pathEnd"
  | "text" | "mutedText" | "line";

export type ThemeColors = Readonly<Record<ColorName, string>>;

export type ColorGroup = "meaning" | "steps" | "alliance" | "marks" | "interface";

export const COLOR_GROUPS: readonly { id: ColorGroup; label: string }[] = [
  { id: "meaning", label: "Meanings" },
  { id: "steps", label: "Auto steps" },
  { id: "alliance", label: "Alliances" },
  { id: "marks", label: "Field marks" },
  { id: "interface", label: "Interface" },
];

export interface ColorSpec { name: ColorName; label: string; group: ColorGroup; hint?: string }

export const COLOR_SPECS: readonly ColorSpec[] = [
  { name: "trajectory", label: "Planned route", group: "meaning", hint: "Planned routes, zones, waypoints between the ends, and information." },
  { name: "robot", label: "Robot", group: "meaning", hint: "The robot's outline, terrain and warnings." },
  { name: "success", label: "Success", group: "meaning", hint: "Valid values, finished states and game pieces." },
  { name: "obstacle", label: "Obstacles and errors", group: "meaning", hint: "Obstacles, avoid zones, errors and danger." },
  { name: "command", label: "Commands", group: "meaning", hint: "Commands and events along a route." },
  { name: "rotation", label: "Rotation targets", group: "meaning", hint: "Rotation targets and the direction a waypoint faces." },
  { name: "selection", label: "Selection and accent", group: "meaning", hint: "The selected item, primary buttons, focus and the first waypoint." },
  { name: "step1", label: "Starting route", group: "steps", hint: "The step whose route starts the auto." },
  { name: "step2", label: "Route color 2", group: "steps", hint: "The other steps that drive take route colors 2, 3 and 4 in turn." },
  { name: "step3", label: "Route color 3", group: "steps" },
  { name: "step4", label: "Route color 4", group: "steps" },
  { name: "stepNeutral", label: "Steps that don't drive", group: "steps", hint: "Runs, waits and autos that drive nothing." },
  { name: "allianceBlue", label: "Blue alliance", group: "alliance" },
  { name: "allianceRed", label: "Red alliance", group: "alliance" },
  { name: "pathStart", label: "Path start", group: "marks", hint: "The ring around a path's first waypoint." },
  { name: "pathEnd", label: "Path end", group: "marks", hint: "The ring around a path's last waypoint." },
  { name: "text", label: "Text", group: "interface" },
  { name: "mutedText", label: "Secondary text", group: "interface" },
  { name: "line", label: "Borders", group: "interface" },
];

export const COLOR_NAMES: readonly ColorName[] = COLOR_SPECS.map((spec) => spec.name);

/** the meaning colours, each marking one thing across the field and the interface. */
export const MEANING_NAMES: readonly ColorName[] = COLOR_SPECS.filter((spec) => spec.group === "meaning").map((spec) => spec.name);
/** the colours of the steps that drive, the starting route first. */
export const STEP_NAMES = ["step1", "step2", "step3", "step4"] as const satisfies readonly ColorName[];

/** the editor's own colours. */
export const DEFAULT_COLORS: ThemeColors = {
  trajectory: "#4a90d9", robot: "#e8834a", success: "#4caf7d", obstacle: "#cf6679",
  command: "#9b72cf", rotation: "#2dd4bf", selection: "#ffc544",
  step1: "#99f617", step2: "#e737d4", step3: "#f0f9bb", step4: "#66a70c", stepNeutral: "#b6bec9",
  allianceBlue: "#4a90d9", allianceRed: "#cf6679",
  pathStart: "#22d36a", pathEnd: "#ff4d4d",
  text: "#d4d4d4", mutedText: "#8f8f8f", line: "#2a2a2a",
};

export type PresetId = "default" | "deuteranopia" | "protanopia" | "tritanopia" | "highContrast";

export interface Preset {
  id: PresetId;
  label: string;
  /** the colour vision the preset is made for; presetRules.test.ts checks its colours as that vision sees them. */
  vision: Vision;
  hint: string;
  colors: ThemeColors;
}

/**
 * each colour-vision preset keeps, as its vision and normal vision both see
 * it: the meaning colours 12 CIEDE2000 apart and 12 from every step color,
 * the step colours and the neutral 15 apart, the two alliances and the two
 * path ends 20 apart, and each path end 12 from the planned route, the
 * selection and rotation targets. Step colours keep 25 degrees of hue and 15
 * CIEDE2000 from every meaning colour in normal vision, as the default's do.
 */
export const PRESETS: readonly Preset[] = [
  { id: "default", label: "Default", vision: "normal", hint: "Tempo's own colors.", colors: DEFAULT_COLORS },
  {
    id: "deuteranopia", label: "Deuteranopia", vision: "deuteranopia",
    hint: "For red-green color blindness with weak green cones, the most common kind.",
    colors: {
      ...DEFAULT_COLORS,
      trajectory: "#3e80f3", robot: "#f2b496", success: "#89edd8", obstacle: "#e57f99",
      command: "#e3c0fc", rotation: "#0a929e", selection: "#ffc544",
      step1: "#03bd00", step2: "#f156e6", step3: "#f3ffe3", step4: "#2c9854", stepNeutral: "#96a6af",
      allianceBlue: "#3e80f3", allianceRed: "#e0712a",
      pathStart: "#3c9967", pathEnd: "#ec7923",
    },
  },
  {
    id: "protanopia", label: "Protanopia", vision: "protanopia",
    hint: "For red-green color blindness with weak red cones, where reds look dark.",
    colors: {
      ...DEFAULT_COLORS,
      trajectory: "#b1c3fc", robot: "#ebb68c", success: "#69e9d0", obstacle: "#f967ab",
      command: "#c281fc", rotation: "#3e9686", selection: "#f1ac0b",
      step1: "#1cff1e", step2: "#e917dc", step3: "#ea4e54", step4: "#3b963c", stepNeutral: "#abadb8",
      allianceBlue: "#4f8ff0", allianceRed: "#e8913a",
      pathStart: "#12960a", pathEnd: "#fe3a5f",
    },
  },
  {
    id: "tritanopia", label: "Tritanopia", vision: "tritanopia",
    hint: "For blue-yellow color blindness.",
    colors: {
      ...DEFAULT_COLORS,
      trajectory: "#8181ff", robot: "#ba8c24", success: "#aaebc3", obstacle: "#fc3d97",
      command: "#d1c1ff", rotation: "#46926e", selection: "#ffc544",
      step1: "#b7d905", step2: "#d24cf7", step3: "#738e15", step4: "#0fc804", stepNeutral: "#938c94",
      allianceBlue: "#4a90d9", allianceRed: "#cf6679",
      pathStart: "#52c454", pathEnd: "#ff3c5e",
    },
  },
  {
    id: "highContrast", label: "High contrast", vision: "normal",
    hint: "Brighter marks, text and borders.",
    colors: {
      ...DEFAULT_COLORS,
      trajectory: "#51aef3", robot: "#ff8121", success: "#69f5b0", obstacle: "#ff80a9",
      command: "#d5b0ff", rotation: "#0fc4cc", selection: "#ffc544",
      allianceBlue: "#8fa6ff", allianceRed: "#ff8c8c",
      pathStart: "#3ddc5c", pathEnd: "#ff7b35",
      text: "#f5f5f5", mutedText: "#c4c4c4", line: "#5c5c5c",
    },
  },
];

export const PRESET_BY_ID: ReadonlyMap<string, Preset> = new Map(PRESETS.map((preset) => [preset.id, preset]));
