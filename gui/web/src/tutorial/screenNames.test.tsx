import { cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it } from "vitest";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { useEditorStore, type Waypoint } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { formatQuantityText } from "../units/measurements";
import { withNames } from "../vocabulary/names";
import { setWorkspaceActivity } from "../workspace/activity";
import { checkIssue } from "./checks";
import { extendedIssue } from "./extendedChecks";
import { LESSONS, seedPath } from "./lessons";
import { NESTED_AUTO_NAME, capturePractice, seedPractice } from "./practiceWorkspace";
import { stepInUnits } from "./stepModel";
import terms from "./terms.json";

beforeEach(() => { localStorage.clear(); setWorkspaceActivity("practice"); useSettingsStore.setState({ units: "m", angularUnit: "rad", simpleNames: false }); });
afterEach(() => { cleanup(); setWorkspaceActivity("workspace"); useSettingsStore.setState({ simpleNames: false }); });

const step = (lesson: string, id: string) => LESSONS.find((entry) => entry.id === lesson)!.steps.find((entry) => entry.id === id)!;
const said = (lesson: string, id: string, simple: boolean) => withNames(stepInUnits(step(lesson, id), useSettingsStore.getState()).goal, simple);
/** the label of the panel row that holds a step's field, without its unit. */
function rowLabel(lesson: string, id: string): string {
  const field = document.querySelector<HTMLElement>(step(lesson, id).target);
  expect(field, `${lesson}/${id}: the field shows`).not.toBeNull();
  return field!.closest(".right-panel__row")!.querySelector(".right-panel__label")!.textContent!.replace(/\s*\([^)]*\)$/, "");
}

// each field a lesson names, with the waypoint settings that show it.
const fields: { lesson: string; id: string; index: number; edit?: Partial<Waypoint> }[] = [
  { lesson: "heading-and-aim", id: "arrival-angle", index: 1, edit: { heading: { fixedRad: 0 } } },
  { lesson: "heading-and-aim", id: "aim-x", index: 1, edit: { heading: { facePoint: { x: 9, y: 4 } } } },
  { lesson: "heading-and-aim", id: "aim-y", index: 1, edit: { heading: { facePoint: { x: 9, y: 4 } } } },
  { lesson: "arrivals", id: "passing-slow", index: 1 },
  { lesson: "arrivals", id: "passing-fast", index: 1 },
  { lesson: "robot-actions", id: "end-speed", index: 1, edit: { endVel: 1 } },
];

it.each(fields.flatMap((field) => [false, true].map((simple) => ({ ...field, simple }))))(
  "$lesson/$id names its field by the row label on screen (Simple names $simple)", ({ lesson, id, index, edit, simple }) => {
    useSettingsStore.setState({ simpleNames: simple });
    const waypoints = seedPath(lesson).waypoints.map((waypoint, at) => at === index ? { ...waypoint, ...edit } : waypoint);
    useEditorStore.setState({ waypoints, selected: index });
    render(<WaypointInspector index={index} />);
    // a section that starts closed opens from its header.
    for (const head of document.querySelectorAll<HTMLElement>('[data-section] > button[aria-expanded="false"]')) fireEvent.click(head);
    expect(said(lesson, id, simple)).toContain(` in ${rowLabel(lesson, id)}`);
  });

it("names each practice document a menu step chooses the way the practice workspace names it", () => {
  for (const lesson of LESSONS) {
    seedPractice(seedPath(lesson.id), lesson.id);
    const { bundle } = capturePractice();
    const names: Record<string, string> = Object.fromEntries([...Object.values(bundle.paths), ...Object.values(bundle.autos)]
      .map((document) => [document.id, document.name]));
    for (const entry of lesson.steps) {
      if (!entry.choice || entry.choice.menu || !names[entry.choice.value]) continue;
      expect(entry.goal, `${lesson.id}/${entry.id}`).toBe(`Choose ${names[entry.choice.value]}.`);
    }
  }
  expect(step("auto-control", "nested").goal).toBe(`Choose ${NESTED_AUTO_NAME}.`);
  expect(step("auto-control", "nested-menu").goal).toBe("Open Auto.");
});

it("explains the Waypoint 1 bar and the robot config by what the screen shows", () => {
  expect(step("first-motion", "select-leg").why).toBe("The panel shows Waypoint 1 and the drive to it from the waypoint before.");
  expect(step("save-and-deploy", "setup-file").why).toBe("This is the robot config. Robot code passes it to Tempo.");
  for (const term of terms) expect(term.definition).not.toMatch(/Getting here|Imports make/);
});

it("words each check message with the control names on screen", () => {
  const say = (text: ReturnType<typeof checkIssue>) => withNames(formatQuantityText(text ?? "", useSettingsStore.getState()), false);
  expect(say(checkIssue(seedPath("heading-and-aim"), "heading", null))).toMatch(/^Set Waypoint 1 Heading to Angle, Rotation /);
  expect(say(checkIssue(seedPath("heading-and-aim"), "aim-played", null))).toMatch(/^Set Heading to Point, with Aim target X /);
  expect(say(checkIssue(seedPath("speed-and-scope"), "speed", null))).toMatch(/^Set Waypoint 1 Speed to Custom, Velocity /);
  expect(say(checkIssue(seedPath("arrivals"), "through-slow-played", null))).toBe("Set Through fraction to 50%.");
  const stopped = seedPath("arrivals");
  stopped.waypoints[1].junction = { type: "smooth", fraction: 0.5 };
  expect(say(checkIssue(stopped, "through-fast-played", null))).toBe("Set Through fraction to 100%.");
  seedPractice(seedPath("auto-control"), "auto-control");
  expect(say(extendedIssue(step("auto-control", "nested"), seedPath("auto-control"), {} as never))).toBe(`Choose ${NESTED_AUTO_NAME} as the nested auto.`);
  expect(say(extendedIssue(step("alliance-and-origin", "odometry"), seedPath("alliance-and-origin"), {} as never))).toBe("Turn Reset odometry off.");
  expect(terms.find((term) => term.term === "odometry")!.definition).toMatch(/^Reset odometry /);
  expect(say(extendedIssue(step("code-round-trip", "java"), seedPath("code-round-trip"), {} as never))).toMatch(/ in Java Code /);
  expect(say(extendedIssue(step("code-round-trip", "python"), seedPath("code-round-trip"), {} as never))).toMatch(/ in Python Code /);
});
