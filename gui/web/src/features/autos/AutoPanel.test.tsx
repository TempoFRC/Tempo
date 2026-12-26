import { describe, it, expect, beforeEach } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { AutoPage } from "../../test/autoPage";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import type { CommandEffect } from "../robot/robotStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { selectOption, selectOptions } from "../../test/select";
import { findNode, type SetlistNode } from "./tree";
import { GROUP_DESC } from "./labels";

const path = (id: string, name: string, legs: Partial<PathProject["waypoints"][number]>[] = [{}], extra: Partial<PathProject> = {}): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1.5, y: 6.5, heading: { fixedRad: Math.PI / 2 } },
    ...legs.map((leg, i) => ({ id: `${id}-${i + 1}`, x: 3 + i, y: 6, heading: { fixedRad: 0 }, ...leg }))],
  ...extra,
});
const command = (id: string, label: string, effect: CommandEffect = { kind: "none" }) => ({
  id, label, name: label, effect, driveOwnership: "none" as const, codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp: `make${label}` },
});

function seed(children: SetlistNode[]) {
  localStorage.clear();
  useProjectStore.setState({ paths: {
    run: path("run", "Depot Run", [{}, {}]),
    keep: path("keep", "Keep Pose", [{}], { resetOdometry: false }),
  }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT),
    extensions: [{ id: "out", name: "Intake out", extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } }] }, hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1,
    commands: [command("intake", "Intake"), command("deploy", "Deploy", { kind: "set", target: { ref: "out" } })],
    sensors: [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }] }, hydrated: true });
  useSettingsStore.setState({ units: "m", defaultLang: "java", simpleNames: false });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Panel");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  return auto;
}

const state = () => useAutoEditorStore.getState();
const panel = () => within(screen.getByTestId("editor-panel"));
const select = (id: string | null) => act(() => state().selectNode(id));
const kind = () => screen.getByTestId("auto-panel-kind");
/** opens a panel section that starts closed. */
const openSection = (id: string) => {
  const head = document.querySelector<HTMLElement>(`[data-section="${id}"] > button`)!;
  if (head.getAttribute("aria-expanded") !== "true") fireEvent.click(head);
};

describe("the auto, with no step selected", () => {
  beforeEach(() => { seed([{ kind: "composer", id: "d1", composerId: "run" }, { kind: "wait", id: "w1", seconds: 1 }]); });

  it("gives the start in a closed section: the first path, its first waypoint, its heading and the alliance every path runs for", () => {
    render(<AutoPage outline={false} />);
    expect(screen.getByTestId("auto-panel-head")).toHaveTextContent("AutoPanel");
    const head = document.querySelector<HTMLElement>('[data-section="auto.start"] > button')!;
    expect(head).toHaveAttribute("aria-expanded", "false");
    openSection("auto.start");
    expect(panel().getByTestId("auto-start")).toHaveTextContent("PathDepot RunPosition(1.5, 6.5) mHeading1.571 radAllianceBlue");
  });

  it("resets odometry for a path saved without the setting, as its code does, and saves a change on the path", () => {
    render(<AutoPage outline={false} />);
    openSection("auto.start");
    const reset = panel().getByRole("checkbox", { name: "Reset odometry" });
    expect(useProjectStore.getState().paths.run.resetOdometry).toBeUndefined();
    expect(reset).toBeChecked();
    fireEvent.click(reset);
    expect(useProjectStore.getState().paths.run.resetOdometry).toBe(false);
  });

  it("says when the start's reset is off, or no step drives yet", () => {
    seed([{ kind: "composer", id: "d1", composerId: "keep" }]);
    const view = render(<AutoPage outline={false} />);
    openSection("auto.start");
    expect(panel().getByRole("checkbox", { name: "Reset odometry" })).not.toBeChecked();
    view.unmount();
    seed([{ kind: "wait", id: "w", seconds: 1 }]);
    render(<AutoPage outline={false} />);
    openSection("auto.start");
    expect(panel().getByTestId("auto-start")).toHaveTextContent("No drive step.");
  });

  it("goes back to the auto once the selection clears", () => {
    render(<AutoPage outline={false} />);
    select("w1");
    expect(kind()).toHaveTextContent(/^Wait · step 2/);
    select(null);
    expect(kind()).toHaveTextContent("Auto");
  });
});

describe("a selected step", () => {
  it("heads a drive with its kind, number and time, then Drive, Ending early, Waypoint commands and Details", () => {
    seed([{ kind: "composer", id: "d1", composerId: "run" }]);
    render(<AutoPage outline={false} />);
    select("d1");
    expect(kind()).toHaveTextContent(/^Drive · step 1/);
    expect(screen.getByTestId("auto-panel-head")).toHaveTextContent("Depot Run");
    expect([...document.querySelectorAll("[data-section]")].map((section) => section.getAttribute("data-section")))
      .toEqual(["auto.drive", "auto.ending", "auto.commands", "auto.details"]);
    expect(panel().queryByRole("combobox", { name: /extension/i })).toBeNull();
  });

  it("switches a drive's path, and makes a new path from the picker and opens it on Paths", () => {
    seed([{ kind: "composer", id: "d1", composerId: "run" }]);
    render(<AutoPage outline={false} />);
    select("d1");
    selectOption(panel().getByRole("combobox", { name: "Path" }), "keep");
    expect(findNode(state().auto!.root, "d1")).toMatchObject({ composerId: "keep" });
    selectOption(panel().getByRole("combobox", { name: "Path" }), "::new-path");
    const made = Object.values(useProjectStore.getState().paths).find((candidate) => candidate.name.startsWith("New path"))!;
    expect(findNode(state().auto!.root, "d1")).toMatchObject({ composerId: made.id });
    expect(useEditorStore.getState().screen).toEqual({ view: "path", id: made.id });
  });

  it("edits a drive's path in place only from Edit path here", () => {
    seed([{ kind: "composer", id: "d1", composerId: "run" }]);
    render(<AutoPage outline={false} />);
    select("d1");
    expect(state().editingStepId).toBeNull();
    fireEvent.click(panel().getByRole("button", { name: "Edit path here" }));
    expect(state().editingStepId).toBe("d1");
  });

  it("names a drive's run extension and the other autos that drive its path in Details", () => {
    const auto = seed([
      { kind: "composer", id: "d1", composerId: "run" },
      { kind: "composer", id: "d2", composerId: "run", commands: [{ id: "r1", leg: "run-2", phase: "during", commandId: "deploy" }] },
    ]);
    const other = useProjectStore.getState().newAuto("Other Auto");
    useProjectStore.getState().updateAuto(other.id, { root: { kind: "group", id: "o", type: "sequence", children: [{ kind: "composer", id: "o1", composerId: "run" }] } });
    render(<AutoPage outline={false} />);
    select("d1");
    openSection("auto.details");
    const details = panel().getByTestId("step-details");
    expect(details).toHaveTextContent("ExtensionNone");
    expect(details).toHaveTextContent("Also inOther Auto");
    expect(details).not.toHaveTextContent(auto.name);
    select("d2");
    expect(panel().getByTestId("step-details")).toHaveTextContent("Intake out on the way to waypoint 2");
  });

  it("names a command step's command: whether it drives, its footprint and its code name, with a way to the Library", () => {
    seed([{ kind: "command", id: "c1", commandId: "deploy", estDurationS: 1 }]);
    render(<AutoPage outline={false} />);
    select("c1");
    expect(kind()).toHaveTextContent("Command · step 1 · 0–1 s");
    openSection("auto.details");
    expect(panel().getByTestId("context-command")).toHaveTextContent("DrivetrainNot usedFootprintExtends until another command changes itCodedeployCommand");
    const estimate = panel().getByLabelText("estimated duration");
    fireEvent.change(estimate, { target: { value: "2.5" } });
    fireEvent.blur(estimate);
    expect(findNode(state().auto!.root, "c1")).toMatchObject({ estDurationS: 2.5 });
    expect(kind()).toHaveTextContent("Command · step 1 · 0–2.5 s");
    fireEvent.click(panel().getByRole("button", { name: "Open in Library" }));
    expect(useEditorStore.getState().screen).toEqual({ view: "commands", id: "deploy" });
  });

  it("starts a new step at its command's Preview estimate, and times a step without its own by it", () => {
    seed([{ kind: "command", id: "c1", commandId: "" }, { kind: "command", id: "c2", commandId: "intake" }]);
    act(() => useBindingsStore.getState().setBindings((current) => ({ ...current,
      commands: current.commands.map((entry) => ({ ...entry, previewEstimateS: entry.id === "deploy" ? 1.5 : 0.75 })) })));
    render(<AutoPage outline={false} />);
    select("c2");
    // the step has no estimate of its own, so its command's times it.
    expect(panel().getByLabelText("estimated duration")).toHaveValue("0.75");
    expect(findNode(state().auto!.root, "c2")).not.toHaveProperty("estDurationS");
    select("c1");
    selectOption(panel().getByRole("combobox", { name: "Command" }), "deploy");
    expect(findNode(state().auto!.root, "c1")).toMatchObject({ commandId: "deploy", estDurationS: 1.5 });
    expect(kind()).toHaveTextContent("Command · step 1 · 0–1.5 s");
  });

  it("says where commands are made when Library has none", () => {
    seed([{ kind: "command", id: "c1", commandId: "" }]);
    act(() => useBindingsStore.getState().setBindings((current) => ({ ...current, commands: [] })));
    render(<AutoPage outline={false} />);
    select("c1");
    const rows = selectOptions(panel().getByRole("combobox", { name: "Command" }));
    expect(rows.map((row) => row.textContent)).toEqual(["Pick a command", "No commands yet"]);
    expect(rows[1]).toHaveAttribute("aria-disabled", "true");
  });

  it("names a Check's sensor and code, and what a match time waits for", () => {
    seed([{ kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" }, yes: null, no: null }]);
    const view = render(<AutoPage outline={false} />);
    select("k");
    openSection("auto.details");
    expect(panel().getByTestId("context-check")).toHaveTextContent("Passes whenhasNote is trueCodehasNote");
    view.unmount();
    seed([{ kind: "check", id: "k", condition: { kind: "matchTime", seconds: 12 }, yes: null, no: null }]);
    render(<AutoPage outline={false} />);
    select("k");
    openSection("auto.details");
    expect(panel().getByTestId("context-check")).toHaveTextContent("Passes whenmatch time ≥ 12 sCode—");
  });

  it("edits a wait's seconds, and a pending edit does not commit once the code is blocked", () => {
    seed([{ kind: "wait", id: "w", seconds: 1 }]);
    render(<AutoPage outline={false} />);
    select("w");
    expect(screen.getByTestId("auto-panel-head")).toHaveTextContent("Wait 1 s");
    const field = panel().getByLabelText("wait seconds");
    fireEvent.change(field, { target: { value: "2" } });
    fireEvent.blur(field);
    expect(findNode(state().auto!.root, "w")).toMatchObject({ seconds: 2 });
    fireEvent.change(field, { target: { value: "7" } });
    const auto = state().auto, past = state().past;
    act(() => state().setCodeBlocked(true));
    expect(field).toBeDisabled();
    fireEvent.blur(field);
    expect(state().auto).toBe(auto);
    expect(state().past).toBe(past);
  });

  it("switches how a group runs, says what each rule does, and picks a deadline's leader by the steps' names", () => {
    seed([{ kind: "group", id: "g", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "command", id: "c1", commandId: "intake" }] }]);
    render(<AutoPage outline={false} />);
    select("g");
    expect(kind()).toHaveTextContent(/^Group · step 1/);
    expect(panel().getByTestId("step-group")).toHaveTextContent(GROUP_DESC.sequence);
    fireEvent.click(within(panel().getByRole("radiogroup", { name: "Type" })).getByRole("radio", { name: "Deadline" }));
    expect(findNode(state().auto!.root, "g")).toMatchObject({ type: "deadline" });
    expect(panel().getByTestId("step-group")).toHaveTextContent(GROUP_DESC.deadline);
    expect(selectOptions(panel().getByRole("combobox", { name: "Leader" })).map((option) => option.textContent)).toEqual(["Wait 1 s", "Intake"]);
    selectOption(panel().getByRole("combobox", { name: "Leader" }), "c1");
    expect((findNode(state().auto!.root, "g") as Extract<SetlistNode, { kind: "group" }>).children[0].id).toBe("c1");
  });

  it("offers the autos a Run auto step can run, with the host and any cycle off, and opens the one it runs", () => {
    seed([{ kind: "setlist", id: "n", setlistId: "" }]);
    const host = state().auto!;
    const other = useProjectStore.getState().newAuto("Other");
    const looping = useProjectStore.getState().newAuto("Loop");
    useProjectStore.getState().updateAuto(looping.id, { root: { kind: "group", id: "l", type: "sequence", children: [{ kind: "setlist", id: "l1", setlistId: host.id }] } });
    render(<AutoPage outline={false} />);
    select("n");
    const options = selectOptions(panel().getByRole("combobox", { name: "Nested auto" }));
    expect(options.map((option) => option.textContent)).toEqual(["Pick an auto", "Other", "Loop"]);
    expect(options.find((option) => option.textContent === "Loop")).toHaveAttribute("aria-disabled", "true");
    selectOption(panel().getByRole("combobox", { name: "Nested auto" }), other.id);
    fireEvent.click(panel().getByRole("button", { name: "Open auto" }));
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: other.id });
  });

  it("offers Mirror step for a drive of a path that exists or a group that holds one, and not for a wait or a missing path", () => {
    seed([{ kind: "composer", id: "d1", composerId: "run" }, { kind: "composer", id: "d2", composerId: "gone" },
      { kind: "wait", id: "w", seconds: 1 },
      { kind: "group", id: "g", type: "sequence", children: [{ kind: "composer", id: "d3", composerId: "run" }] },
      { kind: "group", id: "h", type: "sequence", children: [{ kind: "wait", id: "w2", seconds: 1 }] }]);
    render(<AutoPage outline={false} />);
    const mirror = () => panel().queryByRole("button", { name: "Mirror step left/right" });
    for (const [id, offered] of [["d1", true], ["d2", false], ["w", false], ["g", true], ["h", false]] as const) {
      select(id);
      expect(mirror() != null, id).toBe(offered);
    }
    select("d1");
    fireEvent.click(mirror()!);
    const copy = Object.values(useProjectStore.getState().paths).find((candidate) => candidate.mirrorOf === "run")!;
    expect(findNode(state().auto!.root, "d1")).toMatchObject({ composerId: copy.id });
    act(() => state().undo());
    expect(findNode(state().auto!.root, "d1")).toMatchObject({ composerId: "run" });
  });

  it("duplicates and removes the selected step from its head", () => {
    seed([{ kind: "wait", id: "w", seconds: 1 }]);
    render(<AutoPage outline={false} />);
    select("w");
    fireEvent.click(panel().getByRole("button", { name: "Duplicate step" }));
    expect(state().auto!.root.children).toHaveLength(2);
    fireEvent.click(panel().getByRole("button", { name: "Remove step" }));
    expect(state().auto!.root.children).toHaveLength(1);
  });

  it("shows the step's own issues first, under Needs attention", () => {
    seed([{ kind: "command", id: "c1", commandId: "gone" }]);
    render(<AutoPage outline={false} issues={[{ nodeId: "c1", code: "missing_command", message: "Pick a command for this step." }]} />);
    select("c1");
    const sections = [...document.querySelectorAll("[data-section]")].map((section) => section.getAttribute("data-section"));
    expect(sections[0]).toBe("auto.attention");
    expect(panel().getByTestId("step-issues")).toHaveTextContent("Pick a command for this step.");
  });
});
