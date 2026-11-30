import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, cleanup, fireEvent, render } from "@testing-library/react";
import type { ComponentProps, ReactNode } from "react";
import { InfoHint } from "../components/InfoHint";
import { probeQuantity, fuzzRenderedQuantities, quantityCoverage, quantityExamples, auditQuantityExamples } from "../test/quantityProbe";
import { MeasurementScope } from "./useMeasurements";
import { scopedUnits } from "./preferences";
import { expectedQuantityText } from "../test/quantityTextOracle";
import { PackReference } from "../features/packs/PackReference";
import { REFERENCE } from "../features/packs/toml/packReference";
import { WHEEL_TREAD_HINT } from "../features/robot/wheelTreads";
import App from "../app/App";
import { PlannerContext } from "../planner/plannerContext";
import type { PlannerService } from "../planner/types";
import { useEditorStore, type HeadingMarker, type Screen } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import type { SetlistNode } from "../features/autos/tree";
import { useSettingsStore } from "../features/settings/settingsStore";
import { SettingsModal, SETTINGS_TABS } from "../features/settings/SettingsModal";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { RobotLimits } from "../features/robot/RobotLimits";
import { RobotConfig } from "../features/robot/RobotConfig";
import { ROBOT_CODE_SECTIONS } from "../features/robotCode/RobotCodeScreen";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePoseStore } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { usePackStore } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { RotationTargetRow } from "../features/paths/RotationTargets";
import { PathItemPanel } from "../features/paths/PathItemPanel";
import { PlaybackBar } from "../features/paths/PlaybackBar";
import { PlanStatus } from "../planner/PlanStatus";
import { CodeView } from "../components/code/CodeView";
import { SegmentCrossingsPane, SegmentExtensionPane, SegmentKeepInPane } from "../features/paths/SegmentSettings";
import { SegmentTolerance } from "../features/paths/SegmentCommands";
import { RegionFields } from "../features/paths/RegionFields";
import { AutoPanel } from "../features/autos/AutoPanel";
import { CalculationHint } from "../components/CalculationHint";
import { robotCalculations } from "../features/robot/robotCalculations";
import { LESSONS } from "../tutorial/lessons";
import { stepInUnits } from "../tutorial/stepModel";
import { checkIssue } from "../tutorial/checks";
import { extendedIssue } from "../tutorial/extendedChecks";
import { formatQuantityText, quantityText, measurement, type QuantityText, type UnitPreferences } from "./measurements";
import { offFieldReason } from "../features/paths/fieldBounds";
import { connectionNote } from "../features/autos/connectors";
import { drawRotationHandle, rotationHint } from "../canvas/input/rotationHandle";
import { recordCanvases } from "../test/recordingCanvas";

const help = vi.hoisted(() => new Map<string, QuantityText>());
vi.mock("./measurements", async (load) => {
  const actual = await load<typeof import("./measurements")>();
  return { ...actual, formatQuantityText: (text: QuantityText, preferences: UnitPreferences) => {
    help.set(JSON.stringify(text), text);
    return actual.formatQuantityText(text, preferences);
  } };
});
vi.mock("../components/form/NumberField", async (load) => {
  const actual = await load<typeof import("../components/form/NumberField")>();
  return { ...actual, NumberField: (props: ComponentProps<typeof actual.NumberField>) => probeQuantity(actual.NumberField, props, "number") };
});
vi.mock("../components/form/UnitLengthField", async (load) => {
  const actual = await load<typeof import("../components/form/UnitLengthField")>();
  return { ...actual, UnitLengthField: (props: ComponentProps<typeof actual.UnitLengthField>) => probeQuantity(actual.UnitLengthField, props, "unitLength") };
});
vi.mock("../features/paths/OptionalNumberField", async (load) => {
  const actual = await load<typeof import("../features/paths/OptionalNumberField")>();
  return { ...actual, OptionalNumberField: (props: ComponentProps<typeof actual.OptionalNumberField>) => probeQuantity(actual.OptionalNumberField, props, "optional") };
});
vi.mock("../components/form/Controls", async (load) => {
  const actual = await load<typeof import("../components/form/Controls")>();
  return { ...actual,
    UnitField: (props: ComponentProps<typeof actual.UnitField>) => probeQuantity(actual.UnitField, props, "unit"),
    LenField: (props: ComponentProps<typeof actual.LenField>) => probeQuantity(actual.LenField, props, "length"),
    MassField: (props: ComponentProps<typeof actual.MassField>) => probeQuantity(actual.MassField, props, "mass"),
  };
});

import { UNIT_CHOICES as choices, UNIT_PAIRS, ALL_UNIT_CHOICES, ALL_UNIT_PAIRS, ALL_ROBOT_UNIT_CHOICES, expectedRobotUnits, INERTIA_UNITS } from "../test/quantityDrafts";
const extension = { frontM: 0.2, backM: 0.1, leftM: 0.04, rightM: 0.03 };
const path: PathProject = { id: "p", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 2, maxA: 3, maxC: 4, maxOmega: 1, maxAlpha: 2, robotLimits: false, waypoints: [
    { id: "start", x: 2, y: 2, heading: { fixedRad: 0.4 } },
    { id: "end", x: 6, y: 3, heading: { fixedRad: 1.2 }, maxVel: 1.5, maxAccel: 2, maxAngVel: 0.8, maxAngAccel: 1.5,
      tolerance: { transM: 0.05, rotRad: 3 * (Math.PI / 180) }, endVel: 0.2, extensionMode: "custom", extension,
      crossings: [{ terrainId: "ramp", allowanceM: 0.1, target: { xM: 3, yM: 2, headingRad: 0.5 } }],
      keepIn: { kind: "rect", minX: 1, minY: 1, maxX: 7, maxY: 5 } },
  ], rotTargets: [{ id: "rotation", kind: "angle", segment: 1, at: 0.5, rad: 45.125 * (Math.PI / 180), turnRateRadPerSec: 90 * (Math.PI / 180) }],
  constraintZones: [{ id: "speed", name: "Slow", startT: 0, endT: 1, maxVel: 1, maxAccel: 2, maxAngVel: 0.5, maxAngAccel: 1 }] };
const nodes: Record<SetlistNode["kind"], SetlistNode> = {
  composer: { id: "drive", kind: "composer", composerId: "p", extensionMode: "custom", extension },
  command: { id: "run", kind: "command", commandId: "cmd", estDurationS: 1 },
  wait: { id: "wait", kind: "wait", seconds: 1 },
  to: { id: "to", kind: "to", x: 4, y: 3, headingRad: 0.5, bias: { dirRad: 0.25, reachM: 0.6 } },
  group: { id: "parallel", kind: "group", type: "parallel", children: [] },
  check: { id: "check", kind: "check", condition: { kind: "matchTime", seconds: 4 }, yes: null, no: null },
  setlist: { id: "nested", kind: "setlist", setlistId: "child" },
};
const routes: Record<Screen["view"], Screen> = { home: { view: "home" }, path: { view: "path", id: "p" },
  auto: { view: "auto", id: "auto" }, robot: { view: "robot" }, code: { view: "code" }, poses: { view: "poses" }, packs: { view: "packs" },
  commands: { view: "commands", id: "cmd" }, sensors: { view: "sensors", id: "sensor" }, extensions: { view: "extensions", id: "ext" } };
const plan = { samples: new Float64Array([0, 2, 2, 0.4, 0, 2, 6, 3, 1.2, 1]), stride: 5, count: 2, duration: 2 };
const planner: PlannerService = { init: async () => {}, planPreview: async () => plan, planRouted: async () => plan,
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] }) };

beforeEach(() => {
  localStorage.clear();
  for (const store of [useEditorStore, useProjectStore, useAutoEditorStore, useSettingsStore, useRobotStore, usePackStore, usePackEditorStore]) {
    store.setState(store.getInitialState() as never, true);
  }
  useBindingsStore.setState({ hydrated: true, bindings: { version: 1, commands: [{ id: "cmd", name: "Collect", label: "Collect",
    driveOwnership: "none", effect: { kind: "set", target: { inline: extension } }, codeRefs: { java: "collect", python: "collect", cpp: "Collect" } }],
    sensors: [{ id: "sensor", label: "Full", codeRefs: { java: "full", python: "full", cpp: "Full" } }] } });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), autoAngularLimits: { velocity: false, acceleration: false },
    maxAngularVelocityRadS: 1, maxAngularAccelerationRadS2: 2, extensions: [{ id: "ext", name: "Intake", extension }] }, hydrated: true });
  useProjectStore.setState({ paths: { p: structuredClone(path) }, autos: {
    auto: { id: "auto", name: "Routine", createdAt: 0, updatedAt: 0, root: { id: "root", kind: "group", type: "sequence", children: Object.values(nodes) } },
    child: { id: "child", name: "Child", createdAt: 0, updatedAt: 0, root: { id: "child-root", kind: "group", type: "sequence", children: [{ kind: "wait", id: "cw", seconds: 1 }] } },
  }, hydrated: true });
  usePoseStore.setState({ poses: { pose: { id: "pose", name: "Pickup", kind: "waypoint", createdAt: 0, updatedAt: 0, x: 3, y: 2, headingRad: 0.6 } }, hydrated: true });
  usePoseEditorStore.setState({ selectedId: "pose" });
  usePackStore.setState({ packs: { pack: { id: "pack", createdAt: 0, updatedAt: 0, fieldImage: null,
    toml: '[meta]\nname = "Field"\nyear = 2026\n[field]\nlengthM = 16\nwidthM = 8\n' } }, activePackId: "pack", hydrated: true });
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); });

const sourceSelector = "code, pre, textarea, mi, .source-editor, .code-editor, .syntax-code, [data-language], .app-settings-section [role='radiogroup'], .app-settings-units [role='radiogroup']";
function checkText(text: string, preferences: UnitPreferences, context: string, linearRate = "") {
  if (preferences.inertiaUnit) text = text.replace(/\b(kg|lb)[·*](m|ft|in)(?:²|\^2|2)/g, (unit) => {
    expect(unit.replace("^2", "²").replace(/2$/, "²").replace("*", "·"), context).toBe(preferences.inertiaUnit);
    return "";
  });
  const expression = /(?:[+-]?\d[\d.e+-]*\s*|\(|(?<=[·/]))(cm|mm|ft|m|in|deg|rad|°|kg|lb)(?=$|[\s/²³,.)])/g;
  const bare = text.trim().match(/^(cm|mm|ft|m|in|deg|rad|°|kg|lb)(?:\/s[²]?)?$/);
  for (const match of [...text.trim().matchAll(expression), ...(bare ? [bare] : [])]) {
    const unit = match[1];
    if (unit === "in" && /^\s+(?:[A-Za-z{]|20\d\d\b)/.test(text.slice((match.index ?? 0) + match[0].length))) continue;
    const following = bare ? bare[0].slice(unit.length) : text.slice((match.index ?? 0) + match[0].length);
    const rate = linearRate || /^[\s)]*\/\s*\(?s(?:²|\^?2)?(?=$|[\s³^)\d,.;])/.exec(following)?.[0] || "";
    const rateUnit = /[²2]/.test(rate) ? preferences.accelerationUnit : preferences.speedUnit;
    const expected = ["rad", "deg", "°"].includes(unit) ? preferences.angularUnit === "rad" ? "rad" : "°"
      : ["kg", "lb"].includes(unit) ? preferences.massUnit ?? "kg"
        : rate ? (rateUnit ?? (preferences.units === "in" ? "ft/s" : "m/s")).split("/")[0] : preferences.units;
    expect(unit === "deg" ? "°" : unit, `${context}: ${text}`).toBe(expected);
  }
}
function audit(preferences: UnitPreferences, context: string) {
  const walker = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT);
  for (let node = walker.nextNode(); node; node = walker.nextNode()) {
    const inertia = node.parentElement?.closest("mrow")?.textContent?.match(/^(kg|lb)·(m|ft|in)2$/)?.[0];
    if (inertia && preferences.inertiaUnit) {
      expect(inertia.replace(/2$/, "²"), context).toBe(preferences.inertiaUnit);
      continue;
    }
    const denominator = node.parentElement?.closest("mfrac")?.lastElementChild?.textContent;
    if (!node.parentElement?.closest(sourceSelector)) checkText(node.textContent ?? "", preferences,
      `${context} ${node.parentElement?.outerHTML.slice(0, 220)}`, (denominator === "s" || denominator === "s2") ? denominator : "");
  }
  for (const element of document.body.querySelectorAll("[title], [aria-label], input")) {
    if (element.closest(sourceSelector) || element.tagName.toLowerCase() === "math") continue;
    for (const attribute of ["title", "aria-label", "placeholder"]) checkText(element.getAttribute(attribute) ?? "", preferences, context);
    if (element instanceof HTMLInputElement) checkText(element.value, preferences, context);
  }
  for (const element of document.body.querySelectorAll('[role="alert"], .cview__issue')) {
    checkText(element.textContent ?? "", preferences, context);
  }
}
async function inspect(content: ReactNode, preferences: UnitPreferences, context: string) {
  const view = render(<PlannerContext.Provider value={planner}>{content}</PlannerContext.Provider>);
  await act(async () => {});
  audit(preferences, context);
  for (const key of view.queryAllByRole("button", { name: "Field key", expanded: false })) {
    fireEvent.click(key); audit(preferences, `${context} field key`); fireEvent.click(key);
  }
  for (const hint of document.querySelectorAll<HTMLElement>(".calculation-hint")) {
    fireEvent.mouseEnter(hint); audit(preferences, `${context} calculation`); fireEvent.keyDown(document, { key: "Escape" });
  }
  fuzzRenderedQuantities(preferences, context);
  view.unmount();
}

test.each(choices)("every screen, inspector and explanation uses %j", async (preferences) => {
  useSettingsStore.setState({ ...preferences, hydrated: true, autoPathLimits: false });
  const recording = recordCanvases();
  for (const route of Object.values(routes)) {
    useEditorStore.setState({ screen: route });
    await inspect(<App />, route.view === "robot" ? expectedRobotUnits(preferences) : preferences, route.view);
  }
  for (const { id } of ROBOT_CODE_SECTIONS) {
    useEditorStore.setState({ screen: { view: "code", id } });
    await inspect(<App />, preferences, `robot code ${id}`);
  }
  useEditorStore.setState({ screen: { view: "packs", id: "pack" } });
  await inspect(<App />, preferences, "pack editor");
  for (const { value } of SETTINGS_TABS) {
    await inspect(<SettingsModal initialTab={value} onClose={() => {}} />, preferences, `settings ${value}`);
  }
  const reference = render(<PackReference onInsert={() => {}} />);
  for (const section of REFERENCE) {
    fireEvent.click(reference.getByRole("button", { name: section.label }));
    audit(preferences, `pack reference ${section.id}`);
  }
  reference.unmount();
  useEditorStore.setState({ ...structuredClone(path), pathId: "p", selected: 1, plan });
  await inspect(<PlaybackBar />, preferences, "path playback");
  await inspect(<PlanStatus stale={false} unrouted={false} hasPack warnings={[quantityText`Speed exceeds ${measurement(2.54, "m/s")} at ${measurement(90, "deg")}.`]}
    onReplan={() => {}} onChoosePack={() => {}} />, preferences, "planner warning");
  await inspect(<CodeView lang="java" onLang={() => {}} regions={null} authored="" onAuthoredChange={() => {}}
    error={null} activeLines={null} revealLine={null} onCursorLine={() => {}} noun="path" onCopy={() => {}} onSave={() => {}}
    issues={[{ message: offFieldReason({ axis: "x", value: 20 }, { lengthM: 16, widthM: 8, slackM: 0.4 }) }]} />, preferences, "export diagnostics");
  for (const index of [0, 1]) await inspect(<WaypointInspector index={index} />, preferences, `waypoint ${index}`);
  await inspect(<><SegmentTolerance index={1} /><SegmentCrossingsPane index={1} />
    <SegmentExtensionPane index={1} /><SegmentKeepInPane index={1} /></>, preferences, "leg inspectors");
  for (const target of [path.rotTargets![0], { id: "aim", kind: "aim" as const, segment: 1, at: 0.25, until: 0.75, aimX: 2.54, aimY: 5.08, turnRateRadPerSec: 90 * (Math.PI / 180) }]) {
    await inspect(<RotationTargetRow target={target as HeadingMarker} ordinal={1} selected onSelect={() => {}} onUpdate={() => {}} onKind={() => {}} />,
      preferences, `rotation ${target.kind}`);
  }
  await inspect(<PathItemPanel item={{ kind: "zone", id: "speed" }} />, preferences, "speed zone");
  for (const region of [{ kind: "rect" as const, minX: 1, minY: 1, maxX: 3, maxY: 3 },
    { kind: "circle" as const, cx: 2, cy: 2, r: 1 }, { kind: "square" as const, cx: 2, cy: 2, side: 1 }]) {
    await inspect(<RegionFields prefix="region" region={region} onChange={() => {}} />, preferences, `region ${region.kind}`);
  }
  useAutoEditorStore.setState({ auto: useProjectStore.getState().autos.auto });
  for (const node of Object.values(nodes)) {
    useAutoEditorStore.setState({ selectedNodeId: node.id });
    await inspect(<AutoPanel issues={[]} editedStep={null} onFinishEditing={() => {}} />, preferences, `auto ${node.kind}`);
  }
  for (const drivetrainType of ["swerve", "differential"] as const) {
    const cfg = { ...useRobotStore.getState().config, drivetrainType };
    await inspect(<RobotLimits cfg={cfg} />, preferences, `limits ${drivetrainType}`);
    for (const calculation of Object.values(robotCalculations(cfg) ?? {})) {
      await inspect(<CalculationHint label={calculation.title} calculation={calculation} />, preferences, calculation.title);
      await inspect(<CalculationHint label={calculation.title} calculation={{ ...calculation, steps: undefined }} />, preferences, `${calculation.title} text`);
    }
  }
  const robot = useRobotStore.getState().config;
  for (const config of [
    { ...robot, drivetrainType: "differential" as const },
    { ...robot, modules: robot.modules.map((module, index) => index === 0 ? { ...module, wheel: "3 in" } : module) },
    { ...robot, driveSpeedAt12V: "0.1 m/s" },
  ]) {
    useRobotStore.setState({ config });
    await inspect(<RobotConfig />, expectedRobotUnits(preferences), "robot hardware variants");
  }
  useRobotStore.setState({ config: robot });
  const canvas = document.createElement("canvas"); document.body.append(canvas);
  drawRotationHandle(canvas.getContext("2d")!, { x: 0, y: 0, radius: 40, angle: 0 }, 1, "red", true, 1.234);
  for (const row of recording.picture().flat().filter((entry) => entry.startsWith("text "))) checkText(row.slice(5), preferences, "canvas");
  canvas.remove();
  checkText(rotationHint(), preferences, "rotation tooltip");
  checkText(formatQuantityText(offFieldReason({ axis: "x", value: 20 }, { lengthM: 16, widthM: 8, slackM: 0.4 }), preferences), preferences, "off-field diagnostic");
  checkText(connectionNote({ nodeId: "drive", routeNodeId: "drive", composerId: "p", fromName: "Previous", headingRad: 0.1, toName: "Route", distanceM: 0.3,
    from: { xM: 1, yM: 1, headingRad: 0 }, to: { xM: 2, yM: 1, headingRad: 0.1 } } as Parameters<typeof connectionNote>[0]), preferences, "connecting drive");
  for (const lesson of LESSONS) for (const authored of lesson.steps) {
    const step = stepInUnits(authored, preferences);
    await inspect(<p>{formatQuantityText(step.goal, preferences)}
      {formatQuantityText(step.why, preferences)}
      {formatQuantityText(checkIssue(path, step.check, null) ?? "", preferences)}
      {formatQuantityText(extendedIssue(step, path, {}) ?? "", preferences)}</p>, preferences, `tutorial ${lesson.id}/${step.id}`);
  }
}, 60000);

test("the unit audit rejects stale physical labels", () => {
  const preferences: UnitPreferences = { units: "in", angularUnit: "rad" };
  for (const label of ["25 cm", "5 mm", "1 ft", "3 m/s", "4 m/s²", "120 in/s", "60 in/s²", "90°", "45 deg", "°/s", "m"]) {
    expect(() => checkText(label, preferences, "stale label")).toThrow();
  }
});

test.each(INERTIA_UNITS)("the unit audit distinguishes %s from mass and length choices", (inertiaUnit) => {
  const preferences = { units: "in" as const, massUnit: "kg" as const, angularUnit: "rad" as const, inertiaUnit };
  expect(() => checkText(`MOI 3 ${inertiaUnit}`, preferences, "selected MOI")).not.toThrow();
  for (const stale of [...INERTIA_UNITS, "kg·in²", "lb·m²"].filter((unit) => unit !== inertiaUnit)) {
    expect(() => checkText(`MOI 3 ${stale}`, preferences, "stale MOI")).toThrow();
  }
  expect(() => checkText("3 m", preferences, "stale length")).toThrow();
  expect(() => checkText("3 lb", preferences, "stale mass")).toThrow();
});

test.each([...UNIT_PAIRS, ...ALL_ROBOT_UNIT_CHOICES.map((robotUnits, index) => ({ ...ALL_UNIT_CHOICES[31 - (index % 32)], robotUnits }))])(
  "robot fields, warnings and calculations use their own units under %j", async (settings) => {
    useSettingsStore.setState({ ...settings, hydrated: true, autoPathLimits: false });
    const preferences = expectedRobotUnits(settings.robotUnits === "editor" ? settings : settings.robotUnits);
    const robot = useRobotStore.getState().config;
    for (const config of [robot,
      { ...robot, drivetrainType: "differential" as const },
      { ...robot, driveSpeedAt12V: "0.1 m/s" },
      { ...robot, modules: robot.modules.map((module, index) => index === 0 ? { ...module, wheel: "3 in" } : module) },
    ]) {
      useRobotStore.setState({ config });
      const stored = useRobotStore.getState().config;
      await inspect(<RobotConfig />, preferences, `robot ${config.drivetrainType}/${settings.robotUnits}`);
      expect(useRobotStore.getState().config).toBe(stored);
      expect(useSettingsStore.getState()).toMatchObject(settings);
    }
    useEditorStore.setState({ ...structuredClone(path), pathId: "p", selected: 1, plan });
    await inspect(<WaypointInspector index={1} />, settings, "editor with robot override");
  }, 60000);


test("all rendered help preserves prose and dimensionless values under every unit choice", () => {
  expect(quantityCoverage().length).toBeGreaterThan(100);
  expect(help.size).toBeGreaterThan(150);
  expect([...help.values()]).toContain(WHEEL_TREAD_HINT);
  const texts = [...help.values()];
  for (const preferences of choices) {
    useSettingsStore.setState(preferences);
    const view = render(<>{texts.map((text, index) => <InfoHint key={index} text={text} />)}</>);
    const notes = view.getAllByRole("note");
    for (const [index, text] of texts.entries()) {
      const expected = expectedQuantityText(text, preferences);
      expect(notes[index]).toHaveAttribute("title", expected);
      expect(notes[index]).toHaveAttribute("aria-label", expected);
      if (typeof text === "string") expect(expected).toBe(text);
    }
    expect(view.getByTitle(WHEEL_TREAD_HINT)).toHaveAttribute("aria-label", WHEEL_TREAD_HINT);
    view.unmount();
  }
});

test("every inspector and form control bounds random displays under every editor and robot unit combination", () => {
  expect(quantityCoverage().length).toBeGreaterThan(100);
  const view = render(<></>);
  for (const [seed, settings] of ALL_UNIT_PAIRS.entries()) {
    act(() => useSettingsStore.setState(settings));
    view.rerender(<>{(["editor", "robot"] as const).map((scope) => <MeasurementScope key={scope} value={scope}>
      {quantityExamples(scopedUnits(settings, scope), seed + 1)}
    </MeasurementScope>)}</>);
    auditQuantityExamples(view.container);
  }
  view.unmount();
}, 240000);
