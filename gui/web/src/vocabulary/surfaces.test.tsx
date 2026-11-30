// every name in the editor's names, rendered on each surface that shows it, in
// both forms: with Simple names off each surface reads the code's name, with
// it on the plain one, and the last test checks the surfaces cover the map.
import { afterAll, describe, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { AutoPage } from "../test/autoPage";
import { FieldKey } from "../features/autos/FieldKey";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import type { RunCommand, SetlistNode } from "../features/autos/tree";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useEditorStore, type HeadingMarker } from "../features/paths/pathEditorStore";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { PathItemPanel, usePathItemHead } from "../features/paths/PathItemPanel";
import { RotationTargetRow } from "../features/paths/RotationTargets";
import { usePackStore } from "../features/packs/packStore";
import { usePoseStore } from "../features/poses/poseStore";
import { useRobotStore, DEFAULT_ROBOT } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { drawPathRegions } from "../canvas/path/pathRegions";
import { biasHint } from "../canvas/input/biasHandle";
import { makeTransform } from "../canvas/view/transform";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { NAMES, nameIn, withNames, type NameKey } from "./names";

const covered = new Set<NameKey>();
const MODES = [["off", false], ["on", true]] as const;

/** what a reader or a screen reader meets on the page: its text, and its labels and titles. */
function page(): string {
  const labels = [...document.querySelectorAll("[aria-label], [title]")]
    .flatMap((element) => [element.getAttribute("aria-label") ?? "", element.getAttribute("title") ?? ""]);
  return `${document.body.textContent ?? ""}\n${labels.join("\n")}`;
}

/** asserts the page shows each of `keys` in the form `simple` picks, and records them as covered. */
function expectNames(keys: readonly NameKey[], simple: boolean) {
  const shown = page();
  for (const key of keys) {
    expect(shown, `${key} reads "${nameIn(key, simple)}"`).toContain(nameIn(key, simple));
    covered.add(key);
  }
}

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [[1, 1], [3, 1], [5, 2]].map(([x, y], index) => ({ id: `${id}-${index}`, x, y, heading: { fixedRad: 0 } })),
});

const command = (id: string, label: string) => ({
  id, label, effect: { kind: "none" as const }, driveOwnership: "none" as const,
  codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp: `make${label}` },
});

function seedAuto(children: SetlistNode[], simple: boolean) {
  localStorage.clear();
  useSettingsStore.setState({ units: "m", angularUnit: "deg", simpleNames: simple });
  useProjectStore.setState({ paths: { pickup: path("pickup", "Pickup"), score: path("score", "Score") }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [command("intake", "Intake"), command("stow", "Stow")],
    sensors: [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Names");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
}

const wait = (id: string, seconds = 1): SetlistNode => ({ kind: "wait", id, seconds });
const GROUPS: SetlistNode[] = [
  { kind: "group", id: "g-seq", type: "sequence", children: [wait("w1"), wait("w2")] },
  { kind: "group", id: "g-par", type: "parallel", children: [wait("w3"), wait("w4", 2)] },
  { kind: "group", id: "g-race", type: "race", children: [wait("w5"), wait("w6", 2)] },
  { kind: "group", id: "g-dead", type: "deadline", children: [wait("w7"), wait("w8", 2)] },
];
const CHECK: SetlistNode = { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" }, yes: { kind: "command", id: "yes-c", commandId: "intake" }, no: null };
const ENDING: RunCommand[] = [
  { id: "e1", phase: "endWhen", untilSensor: "note" },
  { id: "e2", phase: "giveUpAfter", seconds: 4 },
  { id: "e3", phase: "onFailure", commandId: "stow" },
];
const AT: RunCommand = { id: "c1", leg: "pickup-1", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.5 } };

afterAll(() => useSettingsStore.setState({ simpleNames: false }));

describe.each(MODES)("with Simple names %s", (_mode, simple) => {
  const GROUP_KEYS = ["group.sequence", "group.parallel", "group.race", "group.deadline"] as const;

  test("the add menu names Check and every group rule", () => {
    seedAuto([], simple);
    render(<AutoPage />);
    fireEvent.click(screen.getByRole("button", { name: "Add step" }));
    const menu = within(screen.getByRole("menu", { name: "Add a step" }));
    expect(menu.getByRole("menuitem", { name: new RegExp(`^${nameIn("check.step", simple)} `) })).toBeVisible();
    for (const key of GROUP_KEYS) expect(menu.getByRole("menuitem", { name: new RegExp(`^${nameIn(key, simple)} `) })).toBeVisible();
    expectNames(["check.step", ...GROUP_KEYS], simple);
  });

  test("the step graph and the timeline name each group by its rule", () => {
    seedAuto(GROUPS, simple);
    render(<AutoPage />);
    for (const group of GROUPS) {
      const key = `group.${(group as Extract<SetlistNode, { kind: "group" }>).type}` as NameKey;
      expect(screen.getByTestId(`step-${group.id}`)).toHaveTextContent(nameIn(key, simple));
    }
    act(() => useAutoEditorStore.getState().selectNode("g-dead"));
    expect(screen.getByTestId("auto-timeline")).toHaveTextContent(nameIn("group.deadline", simple));
    expectNames(GROUP_KEYS, simple);
  });

  test("the inspector titles a group by its rule", () => {
    seedAuto(GROUPS, simple);
    render(<AutoPage outline={false} />);
    for (const group of GROUPS) {
      act(() => useAutoEditorStore.getState().selectNode(group.id));
      const key = `group.${(group as Extract<SetlistNode, { kind: "group" }>).type}` as NameKey;
      expect(screen.getByRole("heading", { name: nameIn(key, simple) })).toBeVisible();
    }
  });

  test("a Check names its test and its two sides in the graph and the panel", () => {
    seedAuto([CHECK], simple);
    render(<AutoPage />);
    act(() => useAutoEditorStore.getState().selectNode("k"));
    expect(screen.getByRole("combobox", { name: nameIn("check.test", simple) })).toBeVisible();
    expectNames(["check.test", "check.yes", "check.no", "check.if"], simple);
  });

  test("a drive's Ending early names its three rows", () => {
    seedAuto([{ kind: "composer", id: "d1", composerId: "pickup", commands: ENDING }], simple);
    render(<AutoPage />);
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    const ending = within(screen.getByTestId("drive-ending"));
    expect(ending.getByRole("combobox", { name: nameIn("end.until", simple) })).toBeVisible();
    expect(ending.getByRole("textbox", { name: nameIn("end.limit", simple) })).toHaveValue("4");
    expect(ending.getByRole("combobox", { name: nameIn("end.fallback", simple) })).toHaveTextContent("Stow");
    expectNames(["end.until", "end.limit", "end.fallback"], simple);
  });

  test("a waypoint command at a point names Progress", () => {
    seedAuto([{ kind: "composer", id: "d1", composerId: "pickup", commands: [AT] }], simple);
    render(<AutoPage outline={false} />);
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    // Waypoint commands starts closed.
    const head = screen.getByTestId("step-commands-section").querySelector<HTMLElement>(":scope > button")!;
    if (head.getAttribute("aria-expanded") !== "true") fireEvent.click(head);
    fireEvent.click(within(screen.getByTestId("step-run-commands")).getByRole("button", { name: "Edit Intake" }));
    expectNames(["at.progress"], simple);
  });

  test("the auto's Key names a Check's empty side", () => {
    seedAuto([], simple);
    render(<FieldKey />);
    fireEvent.click(screen.getByRole("button", { name: /key/i }));
    expectNames(["check.step", "check.no"], simple);
  });

  test("the waypoint inspector names arrivals, tolerance and heading choices", () => {
    localStorage.clear();
    useSettingsStore.setState({ units: "m", angularUnit: "deg", simpleNames: simple });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    usePoseStore.setState({ poses: {}, hydrated: true });
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useEditorStore.setState({ waypoints: [
      { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
      { id: "b", x: 2, y: 1, heading: { facePoint: { x: 8, y: 7 } }, junction: { type: "smooth", fraction: 0.8 }, bias: { dirRad: 0.5, reachM: 0.8 } },
      { id: "c", x: 4, y: 2, heading: "any" },
    ] });
    const view = render(<WaypointInspector index={1} />);
    // controls take their names from the same entries as their labels.
    expect(screen.getByRole("radiogroup", { name: nameIn("arrival.tolerance", simple) })).toBeVisible();
    expect(screen.getByLabelText(nameIn("arrival.passing", simple))).toHaveValue("80");
    expect(screen.getByRole("group", { name: `${nameIn("heading.facing", simple)} point` })).toBeVisible();
    // the arrival choices read on their segments and the heading choices in their hints; the passing fraction names its field.
    expect(screen.getByRole("radiogroup", { name: "waypoint transition" })).toBeVisible();
    expectNames(["arrival.through", "arrival.pause", "arrival.passing", "arrival.tolerance"], simple);
    expect(screen.getByRole("radiogroup", { name: "heading mode" })).toBeVisible();
    expectNames(["heading.any", "heading.face", "heading.facing"], simple);
    view.unmount();
    render(<WaypointInspector index={2} />);
    expect(screen.getByRole("radiogroup", { name: "waypoint transition" })).toBeVisible();
    expectNames(["arrival.finish"], simple);
  });

  test("zones, rotation targets and the field's region labels name a keep-in and an aim", () => {
    localStorage.clear();
    useSettingsStore.setState({ units: "m", angularUnit: "deg", simpleNames: simple });
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useEditorStore.setState({ waypoints: [
      { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
      { id: "b", x: 3, y: 2, heading: "any", keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 5, maxY: 4 } },
    ], rotTargets: [{ id: "r1", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 8, aimY: 4 }] });
    function KeepIn() {
      const head = usePathItemHead({ kind: "keepIn", waypointId: "b" });
      return <><p>{head?.kind}</p><PathItemPanel item={{ kind: "keepIn", waypointId: "b" }} /></>;
    }
    render(<><KeepIn />
      <RotationTargetRow target={useEditorStore.getState().rotTargets[0] as HeadingMarker} ordinal={1} selected onSelect={() => {}} onUpdate={() => {}} onKind={() => {}} /></>);
    expect(screen.getByRole("radio", { name: nameIn("heading.face", simple) })).toBeVisible();
    const keepIn = nameIn("zone.keepIn", simple).toLowerCase();
    expect(screen.getAllByText(`${nameIn("zone.keepIn", simple)} zone`)[0]).toBeVisible();
    expect(screen.getByLabelText(`${keepIn} 1 waypoint`)).toBeVisible();
    const ctx = { save: vi.fn(), restore: vi.fn(), beginPath: vi.fn(), rect: vi.fn(), arc: vi.fn(), setLineDash: vi.fn(),
      fill: vi.fn(), stroke: vi.fn(), fillRect: vi.fn(), fillText: vi.fn(), measureText: vi.fn(() => ({ width: 50 })) };
    drawPathRegions(ctx as unknown as CanvasRenderingContext2D, makeTransform(1600, 800, 16, 8, 0), [], useEditorStore.getState().waypoints, 1);
    expect(ctx.fillText.mock.calls.map(([label]) => label)).toEqual([`${nameIn("zone.keepIn", simple)} 1`]);
    expectNames(["zone.keepIn", "heading.face"], simple);
  });

  test("the bias handles' tooltip names the bias, set or faint", () => {
    useSettingsStore.setState({ angularUnit: "deg", simpleNames: simple });
    const bias = nameIn("shape.bias", simple).toLowerCase();
    expect(biasHint(true)).toContain(`Double-click clears the ${bias}.`);
    expect(biasHint(false)).toContain(`add a ${bias}`);
    covered.add("shape.bias");
  });

  test("lesson text written with tokens reads in the same form", () => {
    for (const key of Object.keys(NAMES) as NameKey[]) expect(withNames(`Choose {${key}}.`, simple)).toBe(`Choose ${nameIn(key, simple)}.`);
  });
});

test("the surfaces above show every name in the map", () => {
  expect([...covered].sort()).toEqual(Object.keys(NAMES).sort());
});

