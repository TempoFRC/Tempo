import { formatMeasurement, nudgeAmount, type UnitPreferences } from "../../units/measurements";
// every editor command a key can run: its id, where it applies and the
// chords it has out of the box. Handlers ask the keybind store which
// command a key press runs, so a command listed here is live wherever its
// handler is mounted.
import { parseChord, type Chord, type Modifier } from "./chord";

export type KeyContext = "global" | "paths" | "pathList" | "autos" | "stepList" | "waypoints" | "poseList" | "field" | "code";

export const CONTEXTS: readonly { id: KeyContext; label: string }[] = [
  { id: "global", label: "Global" },
  { id: "paths", label: "Paths" },
  { id: "pathList", label: "Paths: waypoint list" },
  { id: "autos", label: "Autos" },
  { id: "stepList", label: "Autos: step list" },
  { id: "waypoints", label: "Waypoints" },
  { id: "poseList", label: "Waypoints: list" },
  { id: "field", label: "Field" },
  { id: "code", label: "Code view" },
];

/**
 * the key handlers. Each one decides between every command it hears, so a
 * press runs at most one of them.
 * - paths, autos: the editor's key listener (Undo, Redo and the page's
 *   commands) and the sidebar toggles, which hear the same keys.
 * - waypoints: the Waypoints page's commands.
 * - code: the game pack editor's Undo and Redo, which hear a key before its
 *   code editor's Comment lines.
 * - pathRows, pathGrip, stepRows, poseRows: a focused waypoint row, its
 *   reorder grip, a focused step row and a focused row of the Waypoints list.
 * - field: the focused field.
 */
export type Scope = "paths" | "autos" | "waypoints" | "code" | "pathRows" | "pathGrip" | "stepRows" | "poseRows" | "field";

/**
 * handlers stacked on one page: the first hears a key while its element
 * has focus and keeps it from the second, which hears it everywhere else.
 */
export const LAYERS: readonly (readonly [Scope, Scope])[] = [
  ["field", "paths"], ["field", "autos"], ["field", "waypoints"],
  ["pathRows", "paths"], ["pathGrip", "paths"], ["stepRows", "autos"], ["poseRows", "waypoints"],
];

export interface CommandSpec {
  id: string;
  label: string;
  context: KeyContext;
  /** the handlers that run it. */
  scopes: readonly Scope[];
  /** the out-of-the-box chords, in the stored form: a primary and an optional second. */
  defaults: readonly string[];
  /** modifiers a default chord also runs with, held or not. A chord the user records runs only as recorded. */
  tolerate?: readonly Modifier[];
  /** a default chord's letter is a key position, as on a US keyboard, whatever the layout types there. */
  byPosition?: boolean;
  /** explains what the label cannot. */
  hint?: string;
  /** the primary chord is Escape and cannot change: Escape always cancels. The second chord can. */
  fixedPrimary?: boolean;
  /** runs while a text or code editor has focus, so a chord needs Ctrl or Cmd and leaves the editor's own keys alone. */
  inText?: boolean;
  /** runs on a focused list row, where Enter and Space press no button and may be bound. */
  onRow?: boolean;
}

const ALL: readonly Modifier[] = ["ctrl", "alt", "shift", "meta"];

type Entry = Omit<CommandSpec, "context" | "scopes">;

const group = (context: KeyContext, scopes: readonly Scope[], entries: Entry[]): CommandSpec[] =>
  entries.map((entry) => ({ ...entry, context, scopes }));

const nudges = (prefix: string, what: string, tolerate: { near: readonly Modifier[]; far: readonly Modifier[] }): Entry[] =>
  (["Left", "Right", "Up", "Down"] as const).flatMap((way): Entry[] => [
    { id: `${prefix}.nudge${way}`, label: `Nudge ${way.toLowerCase()}`, defaults: [`Arrow${way}`], tolerate: tolerate.near,
      hint: `Moves ${what} across the field.` },
    { id: `${prefix}.nudge${way}Far`, label: `Nudge ${way.toLowerCase()} farther`, defaults: [`Shift+Arrow${way}`], tolerate: tolerate.far,
      hint: `Moves ${what} across the field.` },
  ]);

const NO_COMMAND: readonly Modifier[] = ["shift"];
const ROW = { onRow: true, tolerate: NO_COMMAND } as const;

export const COMMANDS: readonly CommandSpec[] = [
  ...group("global", ["paths", "autos", "code", "waypoints"], [
    { id: "undo", label: "Undo", defaults: ["Mod+z"], tolerate: ["alt", "shift"], inText: true,
      hint: "Undoes the last change to the open path, auto, game pack or saved waypoints. Text fields keep their own undo; in the game pack editor the TOML is the pack, and Undo undoes it." },
    { id: "redo", label: "Redo", defaults: ["Mod+y", "Mod+Shift+z"], tolerate: ["alt", "shift"], inText: true },
  ]),
  ...group("global", ["paths", "autos"], [
    { id: "global.toggleList", label: "Show or hide the list", defaults: ["Mod+b"], byPosition: true,
      hint: "Opens the quick switch on Paths, Autos and Field." },
    { id: "global.toggleProperties", label: "Show or hide properties", defaults: ["Mod+Alt+b"], byPosition: true,
      hint: "The properties sidebar of the path and auto editors." },
  ]),
  ...group("global", ["autos"], [
    { id: "autos.playback", label: "Play or pause auto", defaults: ["Mod+Enter"], inText: true,
      hint: "Plays the whole auto while a step or its path is selected." },
  ]),

  ...group("paths", ["paths"], [
    { id: "paths.delete", label: "Delete selection", defaults: ["Delete", "Backspace"], tolerate: ALL,
      hint: "Removes the selected waypoints, zone or command." },
    { id: "paths.copy", label: "Copy waypoints", defaults: ["Mod+c"], tolerate: ["shift", "alt"] },
    { id: "paths.paste", label: "Paste waypoints", defaults: ["Mod+v"], tolerate: ["shift", "alt"] },
    { id: "paths.deselect", label: "Deselect", defaults: ["Escape"], tolerate: ALL, fixedPrimary: true },
    { id: "paths.toolSelect", label: "Select tool", defaults: ["v"], hint: "Clicks on the field select what they land on." },
    { id: "paths.toolWaypoint", label: "Waypoint tool", defaults: ["w"], hint: "The next click on the field adds a waypoint." },
    ...nudges("paths", "the selected waypoints", { near: ALL, far: ["ctrl", "alt", "meta"] }),
  ]),
  ...group("pathList", ["pathRows"], [
    { id: "pathList.next", label: "Select next waypoint", defaults: ["ArrowDown"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.previous", label: "Select previous waypoint", defaults: ["ArrowUp"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.first", label: "Select first waypoint", defaults: ["Home"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.last", label: "Select last waypoint", defaults: ["End"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.extendNext", label: "Add or remove the next waypoint", defaults: ["Shift+ArrowDown"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.extendPrevious", label: "Add or remove the previous waypoint", defaults: ["Shift+ArrowUp"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.extendFirst", label: "Add or remove the first waypoint", defaults: ["Shift+Home"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
    { id: "pathList.extendLast", label: "Add or remove the last waypoint", defaults: ["Shift+End"], tolerate: ["ctrl", "alt", "meta"], onRow: true },
  ]),
  ...group("pathList", ["pathGrip"], [
    { id: "pathList.moveUp", label: "Move waypoint up", defaults: ["ArrowUp"], tolerate: ALL, onRow: true, hint: "With the waypoint's reorder grip focused." },
    { id: "pathList.moveDown", label: "Move waypoint down", defaults: ["ArrowDown"], tolerate: ALL, onRow: true, hint: "With the waypoint's reorder grip focused." },
  ]),

  ...group("autos", ["autos"], [
    { id: "autos.delete", label: "Delete step", defaults: ["Delete", "Backspace"], tolerate: ALL,
      hint: "Removes the selected step while focus is on the step list, its row or the field." },
    { id: "autos.deselect", label: "Deselect", defaults: ["Escape"], tolerate: ALL, fixedPrimary: true,
      hint: "Closes an open drive command first. From the step's settings, goes back to its row." },
  ]),
  ...group("stepList", ["stepRows"], [
    { id: "stepList.next", label: "Select next step", defaults: ["ArrowDown"], ...ROW },
    { id: "stepList.previous", label: "Select previous step", defaults: ["ArrowUp"], ...ROW },
    { id: "stepList.first", label: "Select first step", defaults: ["Home"], ...ROW },
    { id: "stepList.last", label: "Select last step", defaults: ["End"], ...ROW },
    { id: "stepList.into", label: "Go into group", defaults: ["ArrowRight"], ...ROW, hint: "Selects the first step inside a group or Check." },
    { id: "stepList.out", label: "Go to the enclosing group", defaults: ["ArrowLeft"], ...ROW },
    { id: "stepList.select", label: "Select step", defaults: ["Space"], ...ROW },
    { id: "stepList.edit", label: "Open step settings", defaults: ["Enter", "F2"], ...ROW, hint: "Moves focus into the selected step's settings." },
    { id: "stepList.moveUp", label: "Move step up", defaults: ["Alt+ArrowUp"], tolerate: ["ctrl", "shift", "meta"], onRow: true,
      hint: "Within its group." },
    { id: "stepList.moveDown", label: "Move step down", defaults: ["Alt+ArrowDown"], tolerate: ["ctrl", "shift", "meta"], onRow: true,
      hint: "Within its group." },
    { id: "stepList.duplicate", label: "Duplicate step", defaults: ["Mod+d"], tolerate: ["shift"], onRow: true },
  ]),

  ...group("waypoints", ["waypoints"], [
    { id: "waypoints.delete", label: "Delete waypoint", defaults: ["Delete", "Backspace"], tolerate: ["shift"] },
    { id: "waypoints.deselect", label: "Deselect", defaults: ["Escape"], tolerate: ["shift"], fixedPrimary: true },
    ...nudges("waypoints", "the selected waypoint", { near: ["shift"], far: [] }),
  ]),
  // Shift with an arrow still nudges the selected waypoint farther from a focused row.
  ...group("poseList", ["poseRows"], [
    { id: "poseList.next", label: "Select next waypoint", defaults: ["ArrowDown"], onRow: true },
    { id: "poseList.previous", label: "Select previous waypoint", defaults: ["ArrowUp"], onRow: true },
    { id: "poseList.first", label: "Select first waypoint", defaults: ["Home"], onRow: true },
    { id: "poseList.last", label: "Select last waypoint", defaults: ["End"], onRow: true },
  ]),

  ...group("field", ["field"], [
    { id: "field.zoomIn", label: "Zoom in", defaults: ["Plus", "="], hint: "With the field focused." },
    { id: "field.zoomOut", label: "Zoom out", defaults: ["-"], hint: "With the field focused." },
    { id: "field.fit", label: "Fit field or route", defaults: ["0"], hint: "With the field focused." },
    { id: "field.pan", label: "Pan mode", defaults: ["Space"], onRow: true, hint: "Turns pan mode on or off, with the field focused." },
    { id: "field.leavePan", label: "Leave pan", defaults: ["Escape"], tolerate: ALL, fixedPrimary: true },
  ]),

  ...group("code", ["code"], [
    { id: "code.comment", label: "Comment lines", defaults: ["Mod+/"], inText: true,
      hint: "Comments out the selected lines, or brings them back." },
  ]),
];

export const COMMAND_BY_ID: ReadonlyMap<string, CommandSpec> = new Map(COMMANDS.map((command) => [command.id, command]));

/** a command's default chord in `slot`, or null when it has none there. */
export function defaultChord(command: CommandSpec, slot: 0 | 1): Chord | null {
  const text = command.defaults[slot];
  return text === undefined ? null : parseChord(text);
}

/** every command id a handler decides between, in order. */
export function groupIds(scope: Scope): string[] {
  return COMMANDS.filter((command) => command.scopes.includes(scope)).map((command) => command.id);
}

export function commandForUnits(command: CommandSpec, preferences: UnitPreferences): CommandSpec {
  if (!/\.nudge/.test(command.id)) return command;
  command = COMMANDS.find((entry) => entry.id === command.id) ?? command;
  const amount = formatMeasurement(nudgeAmount(preferences.units, command.id.endsWith("Far")), "m", preferences);
  return { ...command, label: `${command.label.replace(/ farther$/, "")} ${amount}`,
    hint: command.hint?.replace(" across", ` ${amount} across`) };
}
