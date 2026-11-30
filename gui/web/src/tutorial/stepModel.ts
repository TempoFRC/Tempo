import terms from "./terms.json";
import { scopedUnits, type RobotUnits, type UnitScope } from "../units/preferences";
import { evalNumeric } from "../units/evalNumeric";
import type { Check, Lesson, LessonStep } from "./lessons";
import { measurement, type QuantityText, type TextQuantity, type UnitPreferences } from "../units/measurements";
import { practiceExpression, type PracticeQuantity } from "./quantities";
import { waypointLabel } from "../features/paths/pathFormat";
import type { Piece } from "../features/robotCode/destinations";

export type LessonAction =
  | { kind: "click" }
  | { kind: "type"; value: string; quantities?: Exclude<QuantityText, string>; quantity?: TextQuantity & Partial<Pick<PracticeQuantity, "display">>; tolerance?: number }
  | { kind: "replace"; find: string; value: string; result: string }
  | { kind: "key"; key: string }
  | { kind: "range"; value: number }
  /** a pointer drag on the field; the goal holds until the pointer lets go. */
  | { kind: "drag" }
  | { kind: "dblclick" }
  | { kind: "play" }
  | { kind: "download" }
  /** an edit made outside Tempo, to `file` in the practice project, relative to its folder, or to the file `piece` is written to. */
  | { kind: "edit-file"; file: string }
  | { kind: "edit-file"; piece: Piece }
  | { kind: "wrap" };

export interface AccessControl { target: string; goal: string; ready: string }
export interface StepContext {
  unitsScope?: UnitScope;
  screen?: "path" | "auto" | "robot" | "code" | "packs" | "poses" | "commands" | "sensors" | "home" | "settings";
  document?: string;
  node?: string;
  language?: "java" | "python" | "cpp";
  access?: readonly AccessControl[];
}
export const label = (name: string) => `:is(button, input, textarea, select, [tabindex], [role="slider"])[aria-label="${name}"]`;
export const toggle = (name: string) => `label.tgl:has(input[aria-label="${name}"])`;
export const option = (value: string) => `[role="option"][data-value="${value}"]`;
export const row = (index: number) => `[data-testid="wp-row-${index}"] [data-row-label]`;
/** the path or auto panel's tab: "list" is Properties, "code" is Code. */
export const mode = (value: string) => `[aria-label="Panel"] [role="tab"][data-value="${value}"]`;
/** the timeline's bar for the drive to waypoint `index`, which selects that waypoint. */
export const legBar = (index: number) => `[data-testid="leg-bar-${index}"]`;
/** the head of the panel while waypoint `index` is selected. */
export const waypointHead = (index: number) => `[data-waypoint-head="${index}"]`;
export const nav = (value: string) => `[data-nav="${value}"]`;
export const card = (id: string) => `[data-testid="card-${id}"] .project-card__open`;
/** the Home tab of the bottom nav. */
export const homeTab = nav("home");
/** the path field, where a step drags or double-clicks something drawn on the canvas. */
export const field = '[data-testid="field-canvas"]';
export const pathContext: StepContext = { screen: "path", document: "tutorial-route" };
/** waypoint `index` selected, from its bar in the timeline (the start from its row in the panel). */
export const selected = (index: number): AccessControl => ({ target: index > 0 ? legBar(index) : row(index),
  goal: `Click ${waypointLabel(index)}.`, ready: waypointHead(index) });
export const authoring = (value = "list"): AccessControl => ({ target: mode(value), goal: `Click ${value === "code" ? "Code" : "Properties"}.`, ready: `${mode(value)}[aria-selected="true"]` });
/** a panel section opened by its header, such as "items" or "limits". */
export const section = (id: string, name: string): AccessControl => ({ target: `[data-section="${id}"] > button`,
  goal: `Open ${name}.`, ready: `[data-section="${id}"] > button[aria-expanded="true"]` });
/** a step that opens a closed panel section; one already open counts as done. */
export const openSection = (id: string, name: string, context: StepContext = pathContext) =>
  click(`open-${id}`, `Open ${name}.`, `[data-section="${id}"] > button`, context);
/** nothing selected, so the panel shows the path. */
export const pathPanel: AccessControl = { target: '[aria-label="Selection"] [aria-label="Deselect"]', goal: "Click Deselect.", ready: '[data-section="path"]' };
/** the path's own panel on Properties, with section `id` open when one is named. */
export const pathAccess = (id?: string, name = ""): AccessControl[] => [authoring(), pathPanel, ...(id ? [section(id, name)] : [])];
/** an item from On this path open in the panel. Each step before the last also counts as done once the item is open. */
export function itemAccess(key: string, name: string, editor = `[data-item-panel="${key}"]`, row = `[data-item-key="${key}"]`): AccessControl[] {
  const items = section("items", "On this path");
  return [authoring(), { ...pathPanel, ready: `${pathPanel.ready}, ${editor}` }, { ...items, ready: `${items.ready}, ${editor}` },
    { target: row, goal: `Click ${name} in On this path.`, ready: editor }];
}
/** the timeline's Play or Pause button: "play"/"pause" on a path, "Play auto"/"Pause auto" on an auto. */
const playButton = (context: StepContext) => (state: "play" | "pause") => context.screen === "auto"
  ? `[data-testid="auto-timeline"] button[aria-label="${state === "play" ? "Play auto" : "Pause auto"}"]`
  : `[data-testid="path-timeline"] button[aria-label="${state}"]`;
export const transport = (state: "play" | "pause", context: StepContext = pathContext): StepContext => {
  const button = playButton(context);
  return { ...context, access: [...context.access ?? [], { target: button(state === "play" ? "pause" : "play"),
    goal: state === "play" ? "Press Pause." : "Press Play.", ready: button(state) }] };
};

/** An authored step names one input gesture and the controls needed to reach it. */
export function click(id: string, goal: string, target: string, context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep {
  return { id, title: goal, goal, why, target, action: { kind: "click" }, check, ...context };
}
export function type(id: string, goal: string, target: string, value: string, context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep {
  return { ...click(id, goal, target, context, why, check), action: { kind: "type", value } };
}
export function drag(id: string, goal: string, target: string, context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep {
  return { ...click(id, goal, target, context, why, check), action: { kind: "drag" } };
}
export function dblclick(id: string, goal: string, target: string, context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep {
  return { ...click(id, goal, target, context, why, check), action: { kind: "dblclick" } };
}
export function typeQuantity(unit: string, id: string, goal: string, target: string, input: number | Exclude<QuantityText, string>,
  context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep {
  const parts = typeof input === "number" ? [measurement(input, unit)] : input;
  const quantities = parts.map((part) => typeof part === "string" ? part : { ...part, suffix: false });
  const value = parts.map((part) => typeof part === "string" ? part : part.value).join("");
  return { ...type(id, goal, target, value, context, why, check), action: { kind: "type", value, quantities, quantity: { value: evalNumeric(value)!, unit } } };
}

export function stepInUnits(step: LessonStep, settings: UnitPreferences & { robotUnits?: RobotUnits }): LessonStep {
  const preferences = scopedUnits({ ...settings, robotUnits: settings.robotUnits ?? "editor" }, step.unitsScope ?? "editor");
  if (step.choice?.lengthUnit) {
    const value = preferences.units;
    return { ...step, goal: step.goal.replace("{unit}", value), title: step.title.replace("{unit}", value),
      target: step.choice.menu ? step.target : option(value), choice: { ...step.choice, value } };
  }
  const action = step.action;
  if (action.kind !== "type" || !action.quantities) return step;
  const { value, quantity } = practiceExpression(action.quantities, action.quantity!.unit, preferences);
  return { ...step, goal: step.goal.replace("{value}", value), title: step.title.replace("{value}", value),
    action: { ...action, value, quantity, tolerance: quantity.tolerance } };
}
export function choose(id: string, name: string, value: string, text: string, context: StepContext = pathContext, why: QuantityText = "", check: Check = "action"): LessonStep[] {
  const trigger = /^[[.:]/.test(name) ? name : label(name);
  return [{ ...click(`${id}-menu`, `Open ${text.split("|")[0]}.`, trigger, context), choice: { target: trigger, value, menu: true } },
    { ...click(id, `Choose ${text.split("|")[1]}.`, option(value), { ...context, access: [...context.access ?? [],
      { target: trigger, goal: `Open ${text.split("|")[0]}.`, ready: `${trigger}[aria-expanded="true"]` }] }, why, check), choice: { target: trigger, value } }];
}
export function chooseLengthUnit(id: string, name: string, text: string, context: StepContext): LessonStep[] {
  return choose(id, name, "m", `${text}|{unit}`, context).map((step) => ({ ...step, choice: { ...step.choice!, lengthUnit: true } }));
}
export function play(id: string, check: Check = "play", context: StepContext = pathContext, why: QuantityText = ""): LessonStep {
  const button = playButton(context);
  return { ...click(id, "Press Play.", `${button("play")}, ${button("pause")}`, context, why, check), action: { kind: "play" } };
}
export const openPath = (id = "tutorial-route", name = "Trench to center") => click(`open-${id}`, `Open ${name}.`, card(id), { screen: "home" });
export const home = (id: string, context: StepContext = pathContext) => click(id, "Click Home.", homeTab, context);
/** a bottom-nav tab, or the footer's Settings button; both show on every screen. */
export const toNav = (id: string, name: string) => click(`open-${id}`, `Click ${name}.`, nav(id), { screen: "home" });
export const select = (index: number, context: StepContext = pathContext): LessonStep => ({
  ...click(`select-${index}`, `Click ${waypointLabel(index)}.`, index > 0 ? legBar(index) : row(index), context), selection: index,
});
/** waypoint `index` selected, with its Position section and the section for the drive to it open. */
export const positionContext = (index = 1, document = "tutorial-route"): StepContext => ({ screen: "path", document, access: [authoring(), selected(index),
  section("position", "Position"), ...(index > 0 ? [section("leg", `From ${waypointLabel(index - 1)}`)] : [])] });
export function lesson(id: string, title: string, description: string, steps: LessonStep[], version = 20): Lesson {
  steps = steps.map((step) => {
    const definitions = terms.filter((term) => term.at === `${id}/${step.id}` || term.alsoAt?.includes(`${id}/${step.id}`));
    return definitions.length ? { ...step, why: definitions[0].definition } : step;
  });
  const context = { screen: steps.at(-1)?.screen, document: steps.at(-1)?.document };
  return { id, title, description, version, minutes: Math.max(2, Math.ceil(steps.length / 5)), steps: [...steps,
    { ...click("complete", "Finish lesson.", '[data-tutorial="finish"]', context), action: { kind: "wrap" } }] };
}
