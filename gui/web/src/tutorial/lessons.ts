import type { QuantityText } from "../units/measurements";
import type { PathProject } from "../workspace/projectStore";
import { EXTENDED_LESSONS, type ExtendedCheck } from "./extendedLessons";
import { ROBOT_PROJECT_LESSON } from "./practiceProject";
import { desktopHost } from "../platform/tauriBridge";
import { authoring, choose, click, dblclick, drag, field, itemAccess, label, lesson, openPath, openSection, option, pathAccess, pathPanel, play, positionContext, section, select, selected, transport, type, typeQuantity, type LessonAction, type StepContext } from "./stepModel";

export type Check = "action" | "invalid-code" | "play-start" | "pause" | "play" | "inspect" | "select-leg" | "add-point" | "destination" | "destination-played"
  | "heading" | "heading-played" | "aim-played" | "bias" | "bias-played" | "bias-cleared" | "speed" | "inherit" | "speed-played"
  | "through-slow-played" | "through-fast-played" | "through-played" | "stop-played" | "wait-played" | "event" | "event-played" | "after-played" | ExtendedCheck;
export interface LessonStep extends StepContext {
  id: string;
  title: string;
  goal: string;
  why: QuantityText;
  target: string;
  action: LessonAction;
  check: Check;
  choice?: { target: string; value: string; menu?: boolean; lengthUnit?: boolean };
  selection?: number;
}
export interface Lesson {
  id: string;
  version: number;
  title: string;
  description: string;
  minutes: number;
  steps: readonly LessonStep[];
}
export const DESTINATION = { minX: 9.2, maxX: 9.8, minY: 5.7, maxY: 6.3 };
const position = positionContext();
const customSource = `${label("waypoint limits source")}[value="custom"]`;
const customLimits: StepContext = { ...position, access: [...position.access!,
  { target: label("waypoint limits source"), goal: "Open Speed.", ready: `${customSource}, ${label("waypoint limits source")}[aria-expanded="true"]` },
  { target: option("custom"), goal: "Choose Custom.", ready: customSource }] };
const last = positionContext(2);
const path = { screen: "path", document: "tutorial-route" } as const;
/** the path's Waypoints section, where Add waypoint is. */
const waypoints: StepContext = { ...path, access: pathAccess("waypoints", "Waypoints") };
/** the field with Waypoint 1 selected, where its bias handles show. */
const handles: StepContext = { ...path, access: [authoring(), selected(1)] };
const items: StepContext = { ...path, access: pathAccess("items", "On this path") };
const event: StepContext = { ...path, access: itemAccess("cmd:practice-collect", "Collect") };
/** Waypoint 1's Commands section, where its Add command is. */
const commands: StepContext = { ...path, access: [authoring(), selected(1), section("commands", "Commands")] };

export const LESSONS: readonly Lesson[] = [
  lesson("first-motion", "First motion", "Play and inspect a field crossing.", [
    { ...openPath("tutorial-route", "Across field"), why: "A path joins waypoints, the spots the robot drives to." },
    play("play-route", "play", undefined, "The robot drives around the field obstacles."),
    click("pause", "Press Pause.", '[data-testid="path-timeline"] [aria-label="pause"]', transport("pause"), "Pause stops the robot preview here.", "pause"),
    click("select-leg", "Click the Waypoint 1 bar.", '[data-testid="leg-bar-1"]', undefined, "The panel shows Waypoint 1 and the drive to it from the waypoint before.", "select-leg"),
  ]),
  lesson("draw-route", "Draw and reroute", "Add and position a destination.", [
    openPath(),
    click("add-point", "Click Add waypoint.", '[title="Add a waypoint after the last"]', waypoints, "", "add-point"),
    select(2),
    typeQuantity("m", "place-x", "Enter {value} in X.", label("waypoint x"), 9.5, last),
    typeQuantity("m", "place-y", "Enter {value} in Y.", label("waypoint y"), 6, last, "", "destination"),
    play("replay-route", "destination-played"),
  ]),
  lesson("heading-and-aim", "Position, heading and aim", "Turn at arrival and aim while driving.", [
    openPath(), select(1),
    click("angle-mode", "Click Angle in Heading.", '[aria-label="heading mode"] [data-value="fixed"]', position),
    typeQuantity("deg", "arrival-angle", "Enter {value} in Rotation.", label("heading angle"), 90, position, "Rotation sets which way the robot faces at this waypoint.", "heading"),
    play("replay-angle", "heading-played"),
    click("face-point", "Click Point in Heading.", '[aria-label="heading mode"] [data-value="face"]', position, "The robot keeps facing this field point while it drives."),
    typeQuantity("m", "aim-x", "Enter {value} in {heading.face} X.", label("face x"), 8, position),
    typeQuantity("m", "aim-y", "Enter {value} in {heading.face} Y.", label("face y"), 7, position),
    play("replay-aim", "aim-played"),
  ]),
  lesson("bias", "Bend the curve", "Shape the curve through a waypoint, then clear it.", [
    openPath(), select(1),
    drag("bend", "Drag a faint handle on Waypoint 1.", field, handles, "", "bias"),
    play("replay-bias", "bias-played", undefined, "The robot follows the bent curve."),
    dblclick("clear-bias", "Double-click the handle to remove the {shape.bias:lower}.", field, handles,
      "The faint handles stay for another drag, and Undo also removes a {shape.bias:lower}.", "bias-cleared"),
  ]),
  lesson("speed-and-scope", "Speed and limits", "Use one speed for two waypoints.", [
    openPath(), select(1),
    ...choose("custom-limits", "waypoint limits source", "custom", "Speed|Custom", position),
    typeQuantity("m/s", "set-speed", "Enter {value} in Velocity.", label("max vel"), 3, customLimits, "Velocity is the top speed on the way here.", "speed"),
    select(2),
    ...choose("carry-speed", "waypoint limits source", "previous", "Speed|Same as Waypoint 1", last, "The drive here now uses the same speed as the waypoint before.", "inherit"),
    play("replay-speed", "speed-played", undefined, "The robot may go slower while turning or speeding up."),
  ]),
  lesson("arrivals", "Arrivals and stops", "Compare passing, stopping and waiting.", [
    openPath(), select(1),
    play("through", "through-played", undefined, "{arrival.through} means the robot passes this waypoint without stopping."),
    type("passing-slow", "Enter 50 in {arrival.passing}.", '[data-testid="waypoint-arrival"] input', "50", position,
      "{arrival.passing} sets the speed at this waypoint as a percentage of its speed limit."),
    play("through-slow", "through-slow-played", undefined, "Watch the robot slow down at Waypoint 1."),
    type("passing-fast", "Enter 100 in {arrival.passing}.", '[data-testid="waypoint-arrival"] input', "100", position,
      "100% allows the full speed limit at this point."),
    play("through-fast", "through-fast-played", undefined, "The robot now passes the same point faster."),
    click("stop-mode", "Click Stop in Arrival.", '[aria-label="waypoint transition"] [data-value="stop"]', position),
    play("stop", "stop-played", undefined, "The robot stops at this waypoint before driving on."),
    click("wait-mode", "Click {arrival.pause} in Arrival.", '[aria-label="waypoint transition"] [data-value="wait"]', position, "The robot stays at this waypoint for one second."),
    play("wait", "wait-played"),
  ]),
  lesson("events-and-hooks", "Events and hooks", "Place Collect and Stow on the way to a waypoint.", [
    { ...openPath(), why: "A command tells a robot mechanism what to do." },
    openSection("items", "On this path", { ...path, access: [authoring(), pathPanel] }),
    click("collect", "Click Collect in On this path.", '[data-item-key="cmd:practice-collect"]', items),
    { ...click("move-event", "Drag At to 50%.", label("command position"), event, "This runs Collect when the robot is halfway to the target.", "event"), action: { kind: "range", value: 50 } },
    play("replay-event", "event-played", undefined, "Watch the robot flash when Collect starts."),
    select(1), openSection("commands", "Commands", { ...path, access: [authoring(), selected(1)] }),
    click("add-command", "Click Command in Waypoint 1's Commands.", label("Add command"), commands),
    // Collect is the waypoint's first command, so the added one is its second row. A new row's timing is After arriving.
    ...choose("stow", "command 2", "Stow", "Command|Stow", commands, "After arriving runs Stow once the robot reaches this waypoint."),
    play("after-event", "after-played", undefined, "The robot flashes again when Stow starts."),
  ], 21),
  ...EXTENDED_LESSONS,
];
/** The robot-project lesson writes files through the desktop app and is listed only there. */
export const lessonAvailable = (lesson: Lesson) => lesson.id !== ROBOT_PROJECT_LESSON || desktopHost();
export const availableLessons = () => LESSONS.filter(lessonAvailable);
export function lessonById(id: string): Lesson | undefined {
  return LESSONS.find((lesson) => lesson.id === (id === "move-destination" ? "draw-route" : id));
}

/** Authored destinations leave all obstacle detours to the shipped pack's planner. */
export function seedPath(lessonId = "first-motion"): PathProject {
  const first = lessonId === "first-motion";
  const path: PathProject = {
    id: "tutorial-route", name: first ? "Across field" : "Trench to center", createdAt: 0, updatedAt: 0,
    waypoints: [
      { id: "practice-start", x: 2.4, y: first ? 2.2 : 3, heading: { fixedRad: 0 }, extensionMode: "auto" },
      { id: "practice-destination", x: first ? 13.7 : 8, y: first ? 5.8 : 4, heading: "any", extensionMode: "auto" },
    ],
    fieldLen: 16.541, fieldWid: 8.0693, origin: "blue", resetOdometry: true,
    maxV: 4.5, maxA: 6, maxC: 8.1, robotLimits: lessonId === "robot-settings", endVel: 0,
    rotTargets: [], constraintZones: [], avoidZones: [], disableZones: [], enableZones: [],
  };
  if (["bias", "speed-and-scope", "arrivals"].includes(lessonId)) {
    path.waypoints.push({ id: "practice-finish", x: 9.5, y: 6, heading: "any", extensionMode: "auto" });
  }
  if (lessonId === "arrivals") {
    path.waypoints[0] = { ...path.waypoints[0], x: 7, y: 6 };
    path.waypoints[1] = { ...path.waypoints[1], x: 8.5, y: 6, junction: { type: "smooth" } };
    path.waypoints[2] = { ...path.waypoints[2], x: 10, y: 6 };
  }
  if (lessonId === "events-and-hooks") path.waypoints[1].events = [{ id: "practice-collect", name: "Collect", phase: "at", fraction: 0.25 }];
  return path;
}
