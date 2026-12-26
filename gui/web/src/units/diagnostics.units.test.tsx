import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, render, within } from "@testing-library/react";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore, type AutoProject, type PathProject } from "../workspace/projectStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePackStore } from "../features/packs/packStore";
import { PathCodeMode } from "../features/paths/PathCodeMode";
import { AutoCodeMode } from "../features/autos/AutoCodeMode";
import { PathInspectorPanel } from "../features/paths/PathInspectorPanel";
import { AutoPanel } from "../features/autos/AutoPanel";
import { pathIssues } from "../features/paths/pathIssues";
import { validateAuto } from "../features/autos/validate";
import { pathRoute } from "../features/autos/pathRoute";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { autosFileCode } from "../features/sync/syncPayload";
import { CodeView } from "../components/code/CodeView";
import { PlanStatus } from "../planner/PlanStatus";
import { emitDocumentCode } from "../code";
import { errorText, type QuantityText } from "./measurements";
import { UNIT_CHOICES, ROBOT_UNIT_CHOICES } from "../test/quantityDrafts";
import { MeasurementScope } from "./useMeasurements";
import { expectedQuantityText } from "../test/quantityTextOracle";
import { setWorkspaceActivity } from "../workspace/activity";
import { changeCode, codeValue } from "../test/codeView";
import { RobotMetrics } from "../features/robot/RobotLimits";
import { RobotCodeScreen } from "../features/robotCode/RobotCodeScreen";
import type { RouteConnection } from "../features/autos/routeSummary";
import { LESSONS } from "../tutorial/lessons";
import { checkIssue } from "../tutorial/checks";
import { extendedIssue } from "../tutorial/extendedChecks";
import { TutorialRuntime } from "../tutorial/runtime";
import { freshRecord } from "../tutorial/progress";
import { Coach } from "../tutorial/Coach";
import { withNames } from "../vocabulary/names";

vi.mock("../platform/tauriBridge", async (load) => ({
  ...await load<typeof import("../platform/tauriBridge")>(), isTauri: () => true,
}));

const path: PathProject = {
  id: "outside", name: "Outside", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 3, maxA: 3, maxC: 4,
  waypoints: [{ x: 25.4, y: 1, heading: { fixedRad: 0 } }, { x: 1, y: 12.7, heading: { fixedRad: 0 } }],
};
const child: AutoProject = {
  id: "child", name: "Nested", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "child-root", type: "sequence", children: [
    { kind: "composer", id: "drive", composerId: path.id },
  ] },
};
const auto: AutoProject = {
  id: "auto", name: "Main", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "setlist", id: "nested", setlistId: child.id },
  ] },
};

beforeEach(() => {
  localStorage.clear();
  setWorkspaceActivity("workspace");
  // a robot project is open, so the Code screen shows the autos file and its diagnostics.
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), defaultLang: "java", codebaseDir: "/team/Robot/src/main/java" }, true);
  useProjectStore.setState({ paths: { [path.id]: path }, autos: { auto, child }, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useEditorStore.getState().loadProject(path);
  useEditorStore.getState().select(1);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useAutoEditorStore.getState().loadAuto(auto.id);
  useCodeSyncStore.setState({ live: {}, status: {} });
});

test.each(["swerve", "differential"] as const)("both %s calibration warnings follow live unit changes in each scope", (drivetrainType) => {
  const side = { motor: "Kraken X60", count: 1, gearing: "6.75", wheel: "2.25 in" };
  const config = { ...structuredClone(DEFAULT_ROBOT), drivetrainType, slip: "80",
    modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, ...side })), differential: { left: side, right: side } };
  const view = render(<>{(["editor", "robot"] as const).map((scope) => <MeasurementScope key={scope} value={scope}>
    <section data-testid={`${scope}-ceiling`}><RobotMetrics cfg={{ ...config, driveSpeedAt12V: "4.5 m/s" }} /></section>
    <section data-testid={`${scope}-free`}><RobotMetrics cfg={{ ...config, driveSpeedAt12V: "5.5 m/s" }} /></section>
  </MeasurementScope>)}</>);
  for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
    for (const robotUnits of ROBOT_UNIT_CHOICES) {
      act(() => useSettingsStore.setState({ ...preferences, robotUnits }));
      for (const scope of ["editor", "robot"] as const) {
        const metric = scope === "editor" || robotUnits === "editor" ? preferences.units === "m" : robotUnits.units === "m";
        for (const [name, speed] of [["ceiling", 4.5], ["free", 5.5]] as const) {
          const warnings = view.getByTestId(`${scope}-${name}`).querySelectorAll(".robot-limits__warning");
          expect(warnings).toHaveLength(drivetrainType === "swerve" ? 1 : 2);
          for (const warning of warnings) {
            expect(warning.textContent).toContain(`${Number((speed / (metric ? 1 : 0.3048)).toFixed(2))} ${metric ? "m" : "ft"}/s`);
            expect(warning.textContent).not.toContain(metric ? " ft/s" : " m/s");
          }
        }
      }
    }
  }
});

test.each(["drive", "turn"])("a cached connecting %s updates in the drive's Details", (kind) => {
  const driven: AutoProject = { id: "driven", name: "Driven", createdAt: 0, updatedAt: 0,
    root: { kind: "group", id: "driven-root", type: "sequence", children: [{ kind: "composer", id: "second", composerId: path.id }] } };
  useProjectStore.setState((state) => ({ autos: { ...state.autos, driven } }));
  useAutoEditorStore.getState().loadAuto(driven.id);
  const connection: RouteConnection = {
    nodeId: "second", routeNodeId: "second", composerId: path.id, toName: path.name, fromName: "Previous",
    from: { xM: 1, yM: 1, headingRad: 0 }, to: { xM: 1, yM: 1, headingRad: Math.PI / 2 },
    distanceM: kind === "drive" ? 2.54 : 0, headingRad: Math.PI / 2,
  };
  useAutoEditorStore.setState({ connections: [connection], selectedNodeId: "second" });
  const view = render(<AutoPanel issues={[]} editedStep={null} onFinishEditing={vi.fn()} />);
  const details = view.getByTestId("step-details").querySelector<HTMLElement>(":scope > button")!;
  if (details.getAttribute("aria-expanded") !== "true") act(() => details.click());
  for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
    act(() => useSettingsStore.setState(preferences));
    const expected = kind === "drive" ? `Drives ${preferences.units === "m" ? "2.54 m" : "100 in"}`
      : `Turns ${preferences.angularUnit === "deg" ? "90°" : "1.571 rad"}`;
    const text = [view.container.textContent, ...[...view.container.querySelectorAll("[title]")].map((element) => element.getAttribute("title"))].join("\n");
    expect(text).toContain(expected);
    expect(text).not.toMatch(kind === "drive" ? preferences.units === "in" ? /2\.54 m\b/ : /100\.00 in\b/
      : preferences.angularUnit === "deg" ? /1\.571 rad\b/ : /90°/);
    expect(useAutoEditorStore.getState().connections[0]).toBe(connection);
  }
});

test("every physical tutorial diagnostic updates without replacing its cached feedback", () => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  const route = { ...path, waypoints: [path.waypoints[0], { x: 3, y: 3, heading: { fixedRad: 0 } }, path.waypoints[1]] };
  const messages = new Map<string, QuantityText>();
  const add = (message: QuantityText | null) => {
    if (message && typeof message !== "string") messages.set(JSON.stringify(message), message);
  };
  for (const lesson of LESSONS) for (const step of lesson.steps) {
    add(checkIssue(route, step.check, null));
    add(extendedIssue(step, route, {}));
  }
  const planned = { ...route, waypoints: [route.waypoints[0], { ...route.waypoints[1], heading: { fixedRad: Math.PI / 2 }, maxVel: 1.5 },
    { ...route.waypoints[2], inheritLimits: true }] };
  const plan = { samples: new Float64Array([0, 1, 1, 0, 2]), stride: 5, count: 1, duration: 0 };
  add(checkIssue(planned, "heading-played", plan));
  add(checkIssue(planned, "speed-played", plan));
  expect(messages.size).toBe(20);
  setWorkspaceActivity("practice");
  const runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), planPreview: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn() });
  const lesson = LESSONS[0];
  runtime.state.setState({ lesson, record: freshRecord(lesson) });
  const view = render(<Coach runtime={runtime} />);
  try {
    for (const feedback of messages.values()) {
      act(() => runtime.state.setState({ feedback }));
      for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
        act(() => useSettingsStore.setState(preferences));
        expect(view.container.querySelector(".tutorial-coach__feedback")?.textContent)
          .toBe(withNames(expectedQuantityText(feedback, preferences), useSettingsStore.getState().simpleNames));
        expect(runtime.state.getState().feedback).toBe(feedback);
      }
    }
  } finally { view.unmount(); runtime.dispose(); }
});
afterEach(() => { cleanup(); vi.useRealTimers(); setWorkspaceActivity("workspace"); });

test.each(UNIT_CHOICES)("cached diagnostics update from $units/$angularUnit/$massUnit through every setting", (initial) => {
  useSettingsStore.setState(initial);
  const issues = pathIssues(path, new Map());
  const autoIssues = validateAuto(auto.root, {
    hostSetlistId: auto.id, language: "java", namedCommands: buildNamedCommandLookup([]),
    composerPath: () => path, composerRoute: () => pathRoute(path),
    setlistRoot: (id) => id === child.id ? child.root : undefined, setlistName: () => child.name,
  });
  expect(issues).toHaveLength(2);
  expect(autoIssues.filter((issue) => issue.code === "off-field")).toHaveLength(2);
  let syncMessage: QuantityText = "";
  try { autosFileCode(useSettingsStore.getState().defaultLang); } catch (error) { syncMessage = errorText(error); }
  expect(syncMessage).not.toBe("");
  useCodeSyncStore.setState({ live: { autos: { enabled: false, scope: "" } },
    status: { autos: { state: "blocked", message: syncMessage } } });

  const emitter = emitDocumentCode("path", path, "java");
  expect(emitter.ok).toBe(false);
  if (emitter.ok) throw new Error("Expected an off-field path diagnostic.");
  const message = emitter.issues[0].message;
  const ready = { stale: false, unrouted: false, hasPack: true, onReplan: vi.fn(), onChoosePack: vi.fn() };
  useAutoEditorStore.getState().selectNode("nested");
  const view = render(<>
    <section data-testid="path"><PathCodeMode issues={issues} active /></section>
    <section data-testid="auto"><AutoCodeMode issues={autoIssues} active /></section>
    <section data-testid="waypoint"><PathInspectorPanel issues={issues} /></section>
    <section data-testid="step"><AutoPanel issues={autoIssues} editedStep={null} onFinishEditing={vi.fn()} /></section>
    <section data-testid="robot-code-diagnostics"><RobotCodeScreen section="autos" /></section>
    <section data-testid="parse"><CodeView lang="java" onLang={vi.fn()} regions={null} authored="invalid"
      onAuthoredChange={vi.fn()} activeLines={null} revealLine={null} onCursorLine={vi.fn()} error={{ line: 0, message }} issues={[]} onCopy={vi.fn()} onSave={vi.fn()} copied={false} noun="path" /></section>
    <section data-testid="warning"><PlanStatus {...ready} warnings={[message]} /></section>
    <section data-testid="blocked"><PlanStatus {...ready} blockedReason={message} /></section>
    <section data-testid="unrouted"><PlanStatus {...ready} unrouted unroutedReason={message} /></section>
  </>);
  const editor = within(view.getByTestId("path")).getByRole("textbox", { name: "path code" });
  expect(codeValue(editor)).not.toBe("");
  const autoEditor = within(view.getByTestId("auto")).getByRole("textbox", { name: "Main code, editable" });
  const autoAuthored = codeValue(autoEditor);
  for (const preferences of [...UNIT_CHOICES, initial]) {
    act(() => useSettingsStore.setState(preferences));
    const expected = expectedQuantityText(message, preferences);
    const oldUnit = preferences.units === "in" ? /\d m\b/ : /\d in\b/;
    for (const name of ["path", "auto", "waypoint", "step", "robot-code-diagnostics", "parse", "warning", "blocked", "unrouted"]) {
      const surface = view.getByTestId(name);
      const text = [surface.textContent, ...[...surface.querySelectorAll("[title], [aria-label]")]
        .flatMap((element) => [element.getAttribute("title"), element.getAttribute("aria-label")])].join("\n");
      expect(text, name).not.toMatch(oldUnit);
      expect(text, name).toContain(name === "waypoint" ? expectedQuantityText(issues[1].message, preferences) : expected);
    }
    const warnings = within(view.getByTestId("path")).getByTestId("path-problems");
    expect(warnings.textContent?.match(/The start pose is off/g)).toHaveLength(1);
    expect(within(view.getByTestId("path")).getByRole("button", { name: "Copy" })).toHaveAttribute("title", expect.stringContaining(expected));
    const robotCode = within(view.getByTestId("robot-code-diagnostics"));
    // the autos file's event card shows the generation error, and there is nothing to copy.
    expect(robotCode.getAllByRole("alert").map((alert) => alert.textContent).join("\n")).toContain(expected);
    expect(robotCode.getByRole("button", { name: "Copy" })).toBeDisabled();
    // the path's code is written in the current Angle unit; every other unit leaves it as it is.
    const inUnit = emitDocumentCode("path", path, "java", { angleUnit: preferences.angularUnit });
    expect(codeValue(editor)).toBe(inUnit.ok ? inUnit.full : inUnit.authored?.text);
    expect(codeValue(autoEditor)).toBe(autoAuthored);
    expect(useCodeSyncStore.getState().status.autos?.message).toBe(syncMessage);
  }
});

test("a cached parser refusal preserves physical quantities through the code buffer", () => {
  vi.useFakeTimers();
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
  const view = render(<AutoCodeMode issues={[]} active />);
  const editor = view.getByRole("textbox", { name: "Main code, editable" });
  const authored = codeValue(editor).replace("Setlist main =", "Setlist renamed =");
  expect(authored).not.toBe(codeValue(editor));
  changeCode(editor, authored);
  act(() => vi.advanceTimersByTime(200));
  expect(useAutoEditorStore.getState().codeInvalid).toBe(true);
  for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
    act(() => useSettingsStore.setState(preferences));
    const expected = preferences.units === "in" ? "x = 1000 in" : "x = 25.4 m";
    expect(view.getByRole("alert")).toHaveTextContent(expected);
    expect(view.getByRole("button", { name: "Copy" })).toHaveAttribute("title", expect.stringContaining(expected));
    expect(codeValue(editor)).toBe(authored);
  }
});
