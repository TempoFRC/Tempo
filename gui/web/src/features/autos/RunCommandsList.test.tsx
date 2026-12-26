import { QuantityError } from "../../units/measurements";
import { describe, it, expect, beforeEach, vi } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { AutoPage } from "../../test/autoPage";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { findNode, type RunCommand, type SetlistNode } from "./tree";
import { runCommandIssues } from "./runChecks";
import { openSelect, selectOption, selectOptions } from "../../test/select";
import { generateRoutineSource } from "../../code/codegen";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { expectRowRemoveButton } from "../../test/rowRemoveButton";

const path = (id: string, name: string, ids: boolean): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [[1, 1], [3, 1], [5, 2]].map(([x, y], index) => ({ ...(ids ? { id: `${id}-${index}` } : {}), x, y, heading: { fixedRad: 0 } })),
});

const command = (id: string, label: string, driveOwnership: "none" | "drivetrain" = "none") => ({
  id, label, effect: { kind: "none" as const }, driveOwnership, codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp: `make${label}` },
});

function seed(commands: RunCommand[] = [], second: RunCommand[] = []) {
  localStorage.clear();
  const pickup = path("pickup", "Pickup", true), bare = path("bare", "Bare", false);
  useProjectStore.setState({ paths: { pickup, bare }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [command("intake", "Intake"), command("shoot", "Shoot")],
    sensors: [{ id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } }] }, hydrated: true });
  useSettingsStore.setState({ units: "m" });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Two Note");
  const children: SetlistNode[] = [
    { kind: "composer", id: "d1", composerId: "pickup", ...(commands.length ? { commands } : {}) },
    { kind: "composer", id: "d2", composerId: "bare", ...(second.length ? { commands: second } : {}) },
  ];
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
}

/** the selected step's Waypoint commands. */
const section = () => within(screen.getByTestId("step-run-commands"));
/** the panel section that holds a drive's Waypoint commands, which starts closed. */
const commandsHead = () => document.querySelector<HTMLElement>('[data-section="auto.commands"] > button');
/** selects step `id` and opens its Waypoint commands section; the panel remembers it open afterwards. */
const selectStep = (id: string) => {
  act(() => useAutoEditorStore.getState().selectNode(id));
  const head = commandsHead();
  if (head?.getAttribute("aria-expanded") === "false") fireEvent.click(head);
};
/** renders the side panel with drive step `id` selected. */
const renderStep = (id = "d1", issues?: Parameters<typeof AutoPage>[0]["issues"]) => {
  render(<AutoPage outline={false} issues={issues} />);
  selectStep(id);
};
const drive = (id: string) => findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, id) as Extract<SetlistNode, { kind: "composer" }>;
const texts = (elements: HTMLElement[]) => elements.map((element) => element.textContent);

describe("the auto's Waypoint commands", () => {
  beforeEach(() => seed());

  it("distinguishes repeated commands within and across scopes", () => {
    const commands: RunCommand[] = ["pickup-1", undefined, "gone-a", "pickup-1", undefined, "gone-b"].map((leg, index) => ({
      id: `c${index}`, phase: "during", commandId: "intake", ...(leg == null ? {} : { leg }),
    }));
    seed(commands);
    renderStep();
    const before = drive("d1").commands!;
    const labels = [1, 2, 3, 4, 5, 6].map((position) => `Remove Intake (command ${position})`);
    labels.forEach((label) => {
      const button = screen.getByRole("button", { name: label });
      expectRowRemoveButton(button);
      expect(button).toHaveAttribute("title", label);
    });
    fireEvent.click(screen.getByRole("button", { name: labels[2] }));
    expect(drive("d1").commands).toEqual([1, 4, 3, 2, 5].map((index) => commands[index]));
    expect(screen.queryByTestId("run-command-c0")).toBeNull();
    expect(screen.getByRole("button", { name: labels[2] })).toBe(within(screen.getByTestId("run-command-c3")).getByRole("button", { name: /^Remove / }));
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands).toEqual(before);
  });

  it("adds a command to the open drive step, whole drive, while driving, opens it and focuses its first control", () => {
    render(<AutoPage outline={false} />);
    selectStep("d2");
    expect(commandsHead()).toHaveTextContent("Waypoint commands");
    fireEvent.click(screen.getByRole("button", { name: "add command to the whole drive" }));
    expect(drive("d2").commands).toMatchObject([{ phase: "during", commandId: "" }]);
    const entry = section().getByRole("button", { name: "Edit Unassigned command" });
    expect(entry).toHaveAttribute("aria-expanded", "true");
    expect(entry).toHaveAccessibleDescription("While driving");
    expect(document.activeElement).toBe(screen.getByRole("combobox", { name: "waypoint" }));
    selectOption(screen.getByRole("combobox", { name: "command" }), "shoot");
    expect(drive("d2").commands![0].commandId).toBe("shoot");
    expect(section().getByRole("button", { name: "Edit Shoot" })).toBeInTheDocument();
  });

  it("orders its editor Waypoint, Command, When", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }]);
    renderStep();
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    const editor = screen.getByTestId("run-command-c1").querySelector("[data-run-editor]") as HTMLElement;
    const labels = [...editor.querySelectorAll('[role="combobox"], [role="radiogroup"]')].map((control) => control.getAttribute("aria-label"));
    expect(labels).toEqual(["waypoint", "command", "when"]);
  });

  it("edits a while-driving command's window and writes it", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }]);
    renderStep();
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    const set = (label: string, value: string) => {
      const input = screen.getByLabelText(label);
      fireEvent.change(input, { target: { value } });
      fireEvent.blur(input);
    };
    expect(screen.queryByRole("combobox", { name: "stop command" })).toBeNull();
    expect(screen.queryByText("When it stops")).toBeNull();
    set("window from", "20");
    set("window to", "80");
    expect(drive("d1").commands).toEqual([{ id: "c1", phase: "during", commandId: "intake", from: 0.2, to: 0.8 }]);
    expect(section().getByRole("button", { name: "Edit Intake" }).closest("[data-testid]")!.textContent).toContain("20% to 80%");
    const auto = useAutoEditorStore.getState().auto!;
    const commands = buildNamedCommandLookup(useBindingsStore.getState().bindings.commands);
    const result = generateRoutineSource(auto, "java", { composer: (id) => useProjectStore.getState().paths[id],
      setlist: () => undefined, namedCommands: commands });
    if (!result.ok) throw new QuantityError(JSON.stringify(result.issues));
    expect(result.value.source).toContain(".run(0.2, 0.8, intakeCommand)");
    // the full window leaves nothing stored.
    set("window from", "0");
    set("window to", "100");
    expect(drive("d1").commands).toEqual([{ id: "c1", phase: "during", commandId: "intake" }]);
  });

  it("shows a saved command to run as a window stops as the issue it is, writes the window without it, and clears it", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake", from: 0.2, to: 0.8, onEnd: "shoot" }]);
    const step = drive("d1");
    const issues = runCommandIssues(step, { namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands),
      language: "java" }).map((issue) => ({ ...issue, nodeId: "d1" }));
    expect(issues.map((issue) => issue.code)).toEqual(["stop_command"]);
    renderStep("d1", issues);
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    expect(screen.queryByRole("combobox", { name: "stop command" })).toBeNull();
    expect(within(screen.getByTestId("run-command-c1")).getByRole("alert")).toHaveTextContent(
      "Code can't run Shoot as the command that runs while driving stops. Clear When it stops, then add Shoot as its own command with When set to At, 80% of the way.");
    const auto = useAutoEditorStore.getState().auto!;
    const result = generateRoutineSource(auto, "java", { composer: (id) => useProjectStore.getState().paths[id],
      setlist: () => undefined, namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands) });
    if (!result.ok) throw new QuantityError(JSON.stringify(result.issues));
    expect(result.value.source).toContain(".run(0.2, 0.8, intakeCommand)");
    expect(result.value.source).not.toContain("shootCommand");
    fireEvent.click(screen.getByRole("button", { name: "clear stop command" }));
    expect(drive("d1").commands).toEqual([{ id: "c1", phase: "during", commandId: "intake", from: 0.2, to: 0.8 }]);
    expect(screen.queryByRole("button", { name: "clear stop command" })).toBeNull();
  });

  it("moves a command to another drive step with its settings, onto the leg with the same number, giving that path waypoint ids", () => {
    seed([{ id: "c1", leg: "pickup-2", phase: "during", commandId: "intake" }, { id: "c2", phase: "giveUpAfter", seconds: 3 }],
      [{ id: "c3", phase: "giveUpAfter", seconds: 6 }]);
    renderStep();
    fireEvent.click(within(screen.getByTestId("run-command-c1")).getByRole("button", { name: "Move Intake to another step" }));
    const target = within(screen.getByRole("menu")).getByRole("menuitem", { name: "Step 2 · Drive Bare" });
    expect(target).not.toHaveAccessibleDescription();
    fireEvent.click(target);
    const bareLeg2 = useProjectStore.getState().paths.bare.waypoints[2].id;
    expect(bareLeg2).toEqual(expect.any(String));
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["c2"]);
    expect(drive("d2").commands).toEqual([{ id: "c3", phase: "giveUpAfter", seconds: 6 }, { id: "c1", leg: bareLeg2, phase: "during", commandId: "intake" }]);
    // the whole run's time limit is the step's Ending early, not an entry in the list.
    expect(screen.queryByTestId("run-command-c2")).toBeNull();
    expect(screen.getByLabelText("Give up after")).toHaveValue("3");
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["c1", "c2"]);
  });

  it("keeps a leg command's leg, its point along the leg and its wait when moved to a step whose path has that leg", () => {
    const at: RunCommand = { id: "c1", leg: "pickup-2", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.3 } };
    seed([at]);
    renderStep();
    fireEvent.click(within(screen.getByTestId("run-command-c1")).getByRole("button", { name: "Move Intake to another step" }));
    const target = within(screen.getByRole("menu")).getByRole("menuitem", { name: "Step 2 · Drive Bare" });
    expect(target).not.toHaveAccessibleDescription();
    fireEvent.click(target);
    const bare = useProjectStore.getState().paths.bare;
    expect(drive("d2").commands).toEqual([{ ...at, leg: bare.waypoints[2].id }]);
    selectStep("d2");
    expect(section().getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("30% of the way here");
    expect(runCommandIssues(drive("d2"), { namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands),
      language: "java", path: bare })).toEqual([]);
  });

  it("names what changes when a leg command moves to a step without that leg", () => {
    seed([
      { id: "c1", leg: "pickup-2", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.3 } },
      { id: "c2", leg: "pickup-2", phase: "during", commandId: "shoot" },
    ]);
    const short: PathProject = { ...path("short", "Short", true), waypoints: path("short", "Short", true).waypoints.slice(0, 2) };
    const autoId = useAutoEditorStore.getState().auto!.id;
    useProjectStore.setState((s) => ({ paths: { ...s.paths, short } }));
    useProjectStore.getState().updateAuto(autoId, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "pickup", commands: drive("d1").commands },
      { kind: "composer", id: "d4", composerId: "short" },
    ] } });
    useAutoEditorStore.getState().loadAuto(autoId);
    renderStep();
    const lookup = buildNamedCommandLookup(useBindingsStore.getState().bindings.commands);
    const item = (step: number) => within(screen.getByRole("menu")).queryByRole("menuitem", { name: new RegExp(`^Step ${step} · `) });
    // a command part of the way to waypoint 2 goes to the last waypoint of a path with fewer, at the same share.
    fireEvent.click(within(screen.getByTestId("run-command-c1")).getByRole("button", { name: "Move Intake to another step" }));
    expect(item(2)).toHaveAccessibleDescription("30% of the way to waypoint 1 there. Short has no waypoint 2.");
    fireEvent.keyDown(screen.getByRole("menu"), { key: "Escape" });
    // any other command covers the whole drive of a path with fewer waypoints.
    fireEvent.click(within(screen.getByTestId("run-command-c2")).getByRole("button", { name: "Move Shoot to another step" }));
    expect(item(2)).toHaveAccessibleDescription("Covers the whole drive there. Short has no waypoint 2.");
    fireEvent.click(item(2)!);
    expect(drive("d4").commands).toEqual([{ id: "c2", phase: "during", commandId: "shoot" }]);
    expect(runCommandIssues(drive("d4"), { namedCommands: lookup, language: "java", path: short })).toEqual([]);
  });
  it("groups a step's commands under the whole drive and each waypoint, in the order they were added", () => {
    seed([
      { id: "c1", phase: "during", commandId: "intake" },
      { id: "c2", phase: "before", commandId: "shoot" },
      { id: "c3", leg: "pickup-2", phase: "after", commandId: "shoot" },
    ], [{ id: "c4", phase: "giveUpAfter", seconds: 6 }]);
    renderStep();
    const first = section();
    expect(texts(first.getAllByRole("heading", { level: 4 }))).toEqual(["Whole drive", "Waypoint 2"]);
    expect(first.getAllByRole("button", { name: /^Edit/ }).map((button) => button.getAttribute("aria-label"))).toEqual(["Edit Intake", "Edit Shoot", "Edit Shoot"]);
    expect(texts(first.getAllByRole("button", { name: /^Edit/ }).map((button) => button.querySelector(".sidebar-entry-list__summary") as HTMLElement)))
      .toEqual(["While driving", "Before leaving", "After arriving"]);
    selectStep("d2");
    // the whole run's time limit shows in Ending early and is left out of the list and its count.
    expect(section().queryByRole("button", { name: "Edit Give up after" })).toBeNull();
    expect(screen.getByTestId("step-run-commands-empty")).toBeInTheDocument();
    expect(screen.getByLabelText("Give up after")).toHaveValue("6");
  });

  it("lists the path's own commands in their waypoint's group, dimmed and tagged Path, with a way to open the path", () => {
    seed([{ id: "c1", leg: "pickup-2", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.5 } }]);
    const pickup = useProjectStore.getState().paths.pickup;
    useProjectStore.getState().updatePath("pickup", { waypoints: pickup.waypoints.map((waypoint, index) => index === 2
      ? { ...waypoint, events: [{ id: "e1", phase: "after" as const, name: "Stow" }, { id: "e2", phase: "before" as const, name: "Aim" }] }
      : index === 1 ? { ...waypoint, events: [{ id: "e3", phase: "at" as const, fraction: 0.25, name: "Deploy" }] } : waypoint) });
    renderStep();
    // a command the path runs before leaving for a waypoint is listed at that waypoint, as `.to(n)` and the path editor list it.
    expect(texts(section().getAllByRole("heading", { level: 4 }))).toEqual(["Waypoint 1", "Waypoint 2"]);
    const groups = [...screen.getByTestId("step-run-commands").querySelectorAll<HTMLElement>("[data-group]")];
    expect(groups.map((group) => group.dataset.group)).toEqual(["wp:1", "wp:2"]);
    const own = within(groups[1]);
    // the auto's own command first, then the path's in the order the way there runs them, each dimmed and tagged.
    expect([...groups[1].querySelectorAll("li")].map((item) => item.getAttribute("data-testid")))
      .toEqual(["run-command-c1", "path-command-e2", "path-command-e1"]);
    const stow = screen.getByTestId("path-command-e1");
    expect(stow).toHaveClass("run-cmds__entry--path");
    expect(stow).toHaveTextContent("Stow");
    expect(stow).toHaveTextContent("After arriving");
    expect(within(stow).getByText("Path")).toHaveClass("run-cmds__tag");
    // the path's commands are read here and edited in the path: no editor, no move, no remove.
    expect(within(stow).queryByRole("button", { name: /^Edit|^Remove|^Move/ })).toBeNull();
    expect(within(groups[1]).getByTestId("path-command-e2")).toHaveTextContent("Before leaving");
    expect(within(groups[0]).getByTestId("path-command-e3")).toHaveTextContent("25% of the way here");
    expect(own.getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("50% of the way here");
    // the section's count is the auto's own commands alone.
    expect(commandsHead()).toHaveTextContent(/^Waypoint commands1$/);
    fireEvent.click(within(stow).getByRole("button", { name: "Open Pickup to edit Stow" }));
    expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "pickup" });
    expect(useAutoEditorStore.getState().parked?.id).toBe(useAutoEditorStore.getState().auto!.id);
  });

  it("adds a command after arriving at a waypoint from its group or from Add to a waypoint, which offers no start", () => {
    seed([{ id: "c1", leg: "pickup-2", phase: "after", commandId: "intake" }]);
    renderStep();
    const groupAdd = section().getByRole("button", { name: "add command at Waypoint 2" });
    fireEvent.click(groupAdd);
    const added = useAutoEditorStore.getState().selectedRunCommandId!;
    expect(drive("d1").commands!.find((entry) => entry.id === added)).toEqual({ id: added, phase: "after", commandId: "", leg: "pickup-2" });
    expect(document.activeElement).toBe(screen.getByRole("combobox", { name: "waypoint" }));
    act(() => useAutoEditorStore.getState().selectRunCommand(null));
    fireEvent.click(section().getByRole("button", { name: "Add to a waypoint" }));
    const items = within(screen.getByRole("menu"));
    // the start has no way there, so it holds no command of its own.
    expect(items.getAllByRole("menuitem").map((item) => item.textContent)).toEqual(["Waypoint 1 · (3, 1) m", "Waypoint 2 · (5, 2) m"]);
    fireEvent.click(items.getByRole("menuitem", { name: "Waypoint 1 · (3, 1) m" }));
    const first = useAutoEditorStore.getState().selectedRunCommandId!;
    expect(drive("d1").commands!.find((entry) => entry.id === first)).toEqual({ id: first, phase: "after", commandId: "", leg: "pickup-1" });
    expect(texts(section().getAllByRole("heading", { level: 4 }))).toEqual(["Waypoint 1", "Waypoint 2"]);
  });

  it("puts a command at a waypoint, giving a path without waypoint ids some, and lights the stretch a picker points at", () => {
    render(<AutoPage outline={false} />);
    selectStep("d2");
    fireEvent.click(screen.getByRole("button", { name: "add command to the whole drive" }));
    const waypoint = screen.getByRole("combobox", { name: "waypoint" });
    expect(texts(selectOptions(waypoint))).toEqual(["Whole drive", "Waypoint 1 · (3, 1) m", "Waypoint 2 · (5, 2) m"]);
    const list = openSelect(waypoint);
    fireEvent.pointerMove(within(list).getByRole("option", { name: "Waypoint 2 · (5, 2) m" }));
    expect(useAutoEditorStore.getState().legHover).toEqual({ stepId: "d2", leg: "index:2" });
    fireEvent.keyDown(waypoint, { key: "Escape" });
    expect(useAutoEditorStore.getState().legHover).toBeNull();
    selectOption(waypoint, "wp:2");
    const waypoints = useProjectStore.getState().paths.bare.waypoints;
    expect(waypoints.every((each) => typeof each.id === "string")).toBe(true);
    expect(drive("d2").commands![0]).toMatchObject({ leg: waypoints[2].id, phase: "during" });
    expect(section().getByRole("heading", { level: 4 })).toHaveTextContent("Waypoint 2");
    expect(section().getByRole("button", { name: "Edit Unassigned command" })).toHaveAccessibleDescription("On the way here");
  });

  it("lists a command before leaving for a waypoint under that waypoint, first, on its own leg, the last waypoint included", () => {
    seed([{ id: "c1", leg: "pickup-2", phase: "after", commandId: "intake" }, { id: "c2", leg: "pickup-2", phase: "during", commandId: "shoot" }]);
    renderStep();
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    const when = () => screen.getByRole("combobox", { name: "when" });
    const waypoint = () => screen.getByRole("combobox", { name: "waypoint" });
    // the last waypoint takes Before leaving: it runs at waypoint 1 before the robot leaves for waypoint 2.
    const before = within(openSelect(when())).getByRole("option", { name: "Before leaving" });
    expect(before).not.toHaveAttribute("aria-disabled", "true");
    expect(before).toHaveAccessibleDescription("Runs at the previous waypoint before the robot leaves for this one; the drive waits for it.");
    fireEvent.keyDown(when(), { key: "Escape" });
    selectOption(when(), "before");
    // the When changes, the waypoint and its leg do not.
    expect(drive("d1").commands![0]).toEqual({ id: "c1", leg: "pickup-2", phase: "before", commandId: "intake" });
    expect(section().getByRole("heading", { level: 4 })).toHaveTextContent("Waypoint 2");
    expect(section().getAllByRole("button", { name: /^Edit/ }).map((button) => button.getAttribute("aria-label"))).toEqual(["Edit Intake", "Edit Shoot"]);
    expect(section().getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("Before leaving");
    // moving it keeps its When, on the leg to the waypoint picked; the start is not offered.
    expect(selectOptions(waypoint()).map((option) => option.getAttribute("data-value"))).toEqual(["", "wp:1", "wp:2"]);
    selectOption(waypoint(), "wp:1");
    expect(drive("d1").commands![0]).toEqual({ id: "c1", leg: "pickup-1", phase: "before", commandId: "intake" });
    expect(texts(section().getAllByRole("heading", { level: 4 }))).toEqual(["Waypoint 1", "Waypoint 2"]);
  });

  it("keeps Progress on a leg and on the whole run, and undoes a drag in one step", () => {
    seed([{ id: "c1", leg: "pickup-1", phase: "during", commandId: "intake" }]);
    renderStep();
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    selectOption(screen.getByRole("combobox", { name: "when" }), "at");
    expect(drive("d1").commands![0]).toEqual({ id: "c1", leg: "pickup-1", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.5 } });
    const past = useAutoEditorStore.getState().past.length;
    const slider = screen.getByRole("slider", { name: "command position" });
    // a drag, released away from the slider, is one step.
    fireEvent.pointerDown(slider);
    for (const value of ["55", "65", "75"]) fireEvent.change(slider, { target: { value } });
    fireEvent.pointerUp(document.body);
    expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
    // so is a run of arrow keys while the slider keeps focus.
    slider.focus();
    for (const value of ["76", "77", "78"]) {
      fireEvent.keyDown(slider, { key: "ArrowRight" });
      fireEvent.change(slider, { target: { value } });
      fireEvent.keyUp(slider, { key: "ArrowRight" });
    }
    expect(useAutoEditorStore.getState().past.length).toBe(past + 2);
    fireEvent.blur(slider);
    fireEvent.pointerDown(slider);
    fireEvent.change(slider, { target: { value: "80" } });
    fireEvent.pointerUp(window);
    expect(useAutoEditorStore.getState().past.length).toBe(past + 3);
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands![0].at).toEqual({ kind: "progress", fraction: 0.78 });
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands![0].at).toEqual({ kind: "progress", fraction: 0.75 });
    expect(drive("d1").commands![0]).toMatchObject({ at: { kind: "progress", fraction: 0.75 } });
    expect(section().getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("75% of the way here");
    selectOption(screen.getByRole("combobox", { name: "waypoint" }), "");
    expect(drive("d1").commands![0]).toEqual({ id: "c1", phase: "at", commandId: "intake", at: { kind: "progress", fraction: 0.75 } });
    expect(texts(selectOptions(screen.getByRole("combobox", { name: "at" })))).toEqual(["Progress", "Match time", "Has note"]);
    selectOption(screen.getByRole("combobox", { name: "at" }), "matchTime");
    expect(drive("d1").commands![0].at).toEqual({ kind: "matchTime", seconds: 10 });
    expect(section().getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("At match time 10 s");
  });

  it("keeps one end when, time limit and fallback command per waypoint, and says why a choice is off", () => {
    seed([
      { id: "c1", leg: "pickup-2", phase: "endWhen", untilSensor: "note" },
      { id: "c2", leg: "pickup-2", phase: "during", commandId: "intake" },
      { id: "c3", phase: "endWhen", until: "atSpeed" },
    ], [{ id: "c4", phase: "endWhen", until: "done" }]);
    renderStep();
    fireEvent.click(section().getByRole("button", { name: "Edit Intake" }));
    const when = screen.getByRole("combobox", { name: "when" });
    const options = within(openSelect(when));
    const endWhen = options.getByRole("option", { name: "End when" });
    expect(endWhen).toHaveAttribute("aria-disabled", "true");
    expect(endWhen).toHaveAccessibleDescription("Waypoint 2 already has an end condition.");
    expect(options.getByRole("option", { name: "Give up after" })).toHaveAccessibleDescription("Stops the way to the waypoint once the robot has driven it this long.");
    fireEvent.keyDown(when, { key: "Escape" });
    fireEvent.click(section().getByRole("button", { name: "Edit Has note" }));
    // the reason is the option's description, read once, and stays out of its name.
    const waypoint = screen.getByRole("combobox", { name: "waypoint" });
    const whole = within(openSelect(waypoint)).getAllByRole("option")[0];
    expect(whole).toHaveAttribute("aria-disabled", "true");
    expect(whole).toHaveAccessibleName("Whole drive");
    expect(whole).toHaveAccessibleDescription("The whole drive already has an end condition.");
    fireEvent.keyDown(waypoint, { key: "Escape" });
    // the leg's entry, apart from the whole run's in Ending early, which has the same name.
    const leg = within(document.querySelector<HTMLElement>('[data-row="run-end-until"]')!);
    expect(texts(selectOptions(leg.getByRole("combobox", { name: "End when" })))).not.toContain("No condition");
    selectOption(leg.getByRole("combobox", { name: "End when" }), "code");
    fireEvent.change(leg.getByLabelText("End when code name"), { target: { value: "atSpeed" } });
    expect(drive("d1").commands!.find((entry) => entry.id === "c1")).toEqual({ id: "c1", leg: "pickup-2", phase: "endWhen", until: "atSpeed" });
  });

  it("undoes a typed End when name in one step", () => {
    seed([{ id: "c1", phase: "endWhen", until: "" }]);
    renderStep();
    selectOption(screen.getByRole("combobox", { name: "End when" }), "code");
    const past = useAutoEditorStore.getState().past.length;
    for (const typed of ["a", "at", "atS", "atSpeed"]) fireEvent.change(screen.getByLabelText("End when code name"), { target: { value: typed } });
    expect(drive("d1").commands![0].until).toBe("atSpeed");
    expect(useAutoEditorStore.getState().past.length).toBe(past + 1);
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands![0].until).toBe("");
  });

  it("shows each command its own issues and hands focus on after removal", () => {
    seed([{ id: "c1", leg: "gone", phase: "during", commandId: "intake" }, { id: "c2", leg: "gone", phase: "after", commandId: "shoot" }]);
    const issues = [
      { nodeId: "d1", code: "missing_leg", path: "nodes.d1.commands.c1", runCommand: "c1", message: "This command is at a waypoint that Pickup no longer has. Pick another waypoint, or the whole drive." },
      { nodeId: "d1", code: "missing_leg", path: "nodes.d1.commands.c2", runCommand: "c2", message: "This command is at a waypoint that Pickup no longer has. Pick another waypoint, or the whole drive." },
    ];
    renderStep("d1", issues);
    for (const name of ["Edit Intake", "Edit Shoot"]) {
      fireEvent.click(section().getByRole("button", { name }));
      expect(screen.getByRole("alert")).toHaveTextContent("no longer has");
    }
    expect(screen.getByRole("combobox", { name: "waypoint" })).toHaveTextContent("Missing waypoint");
    expect(section().getByRole("heading", { level: 4 })).toHaveTextContent("Missing waypoint");
    section().getAllByRole("button", { name: /^Remove / }).forEach(expectRowRemoveButton);
    // the last entry hands focus to the one before it, and the only one to Add.
    fireEvent.click(within(screen.getByTestId("run-command-c2")).getByRole("button", { name: /^Remove / }));
    expect(document.activeElement).toBe(section().getByRole("button", { name: "Edit Intake" }));
    fireEvent.click(within(screen.getByTestId("run-command-c1")).getByRole("button", { name: /^Remove / }));
    expect(document.activeElement).toBe(screen.getByRole("button", { name: "add command to the whole drive" }));
    expect(drive("d1").commands).toBeUndefined();
    expect(screen.getByTestId("step-run-commands-empty")).toHaveTextContent("No waypoint commands.");
  });

  it("hands focus to the next entry when a closed one is deleted from the keyboard", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }, { id: "c2", phase: "before", commandId: "shoot" }, { id: "c3", leg: "pickup-1", phase: "after", commandId: "intake" }]);
    renderStep();
    const remove = within(screen.getByTestId("run-command-c2")).getByRole("button", { name: /^Remove / });
    remove.focus();
    fireEvent.keyDown(remove, { key: "Enter" });
    fireEvent.click(remove);
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["c1", "c3"]);
    expect(document.activeElement).toBe(within(screen.getByTestId("run-command-c3")).getByRole("button", { name: "Edit Intake" }));
  });

  it("lists only the selected drive's commands in its inspector, by what each covers, and adds one there", () => {
    seed([
      { id: "c1", phase: "during", commandId: "intake" }, { id: "c2", leg: "pickup-1", phase: "before", commandId: "shoot" },
      { id: "c3", leg: "pickup-2", phase: "endWhen", untilSensor: "note" }, { id: "c4", leg: "pickup-2", phase: "giveUpAfter", seconds: 2 },
    ], [{ id: "c5", phase: "during", commandId: "shoot" }]);
    render(<AutoPage outline={false} />);
    selectStep("d1");
    const list = within(screen.getByTestId("step-run-commands"));
    expect(screen.getByTestId("step-run-commands").querySelector(".run-cmds__step-head")).toBeNull();
    expect(texts(list.getAllByRole("heading", { level: 4 }))).toEqual(["Whole drive", "Waypoint 1", "Waypoint 2"]);
    expect(list.getAllByRole("button", { name: /^Edit/ }).map((button) => button.getAttribute("aria-label")))
      .toEqual(["Edit Intake", "Edit Shoot", "Edit Has note", "Edit Give up after"]);
    expect(commandsHead()).toHaveTextContent(/^Waypoint commands4$/);
    fireEvent.click(list.getByRole("button", { name: "Edit Shoot" }));
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("c2");
    expect(list.getByRole("button", { name: "Edit Shoot" })).toHaveAttribute("aria-expanded", "true");
    fireEvent.click(list.getByRole("button", { name: "add command to the whole drive" }));
    expect(drive("d1").commands).toHaveLength(5);
    expect(drive("d2").commands).toHaveLength(1);
  });

  it("lists a command of a kind this version does not know, offers no fields for it, and deletes it", () => {
    seed([
      { id: "c1", phase: "whileNear", commandId: "intake" } as unknown as RunCommand,
      { id: "c2", phase: "at", commandId: "shoot", at: { kind: "distance", meters: 2 } } as unknown as RunCommand,
    ]);
    const issues = [{ nodeId: "d1", code: "unknown_run_command", path: "nodes.d1.commands.c2", runCommand: "c2", message: "Unknown start." }];
    renderStep("d1", issues);
    expect(section().getByRole("button", { name: "Edit Unknown command" })).toHaveAccessibleDescription("Unknown kind");
    fireEvent.click(section().getByRole("button", { name: "Edit Shoot" }));
    expect(section().getByRole("button", { name: "Edit Shoot" })).toHaveAccessibleDescription("At an unknown condition");
    expect(screen.getByRole("alert")).toHaveTextContent("Unknown start.");
    expect(screen.queryByRole("combobox", { name: "waypoint" })).toBeNull();
    fireEvent.click(within(screen.getByTestId("run-command-c2")).getByRole("button", { name: /^Remove / }));
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["c1"]);
  });

  it("puts a command moved to a waypoint after the waypoint's other commands, stored and exported in the order they were added", () => {
    seed([{ id: "old", leg: "pickup-2", phase: "during", commandId: "intake" }]);
    render(<AutoPage outline={false} />);
    selectStep("d1");
    fireEvent.click(screen.getByRole("button", { name: "add command to the whole drive" }));
    const added = useAutoEditorStore.getState().selectedRunCommandId!;
    selectOption(screen.getByRole("combobox", { name: "command" }), "shoot");
    selectOption(screen.getByRole("combobox", { name: "waypoint" }), "wp:2");
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["old", added]);
    expect(section().getAllByRole("button", { name: /^Edit/ }).map((button) => button.getAttribute("aria-label")))
      .toEqual(["Edit Intake", "Edit Shoot"]);
    const auto = useAutoEditorStore.getState().auto!;
    const lookup = { composer: (id: string) => useProjectStore.getState().paths[id], setlist: () => undefined,
      namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands) };
    const result = generateRoutineSource(auto, "java", lookup);
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    const source = result.value.source;
    expect(source.indexOf(".run(0, 1, intakeCommand)")).toBeLessThan(source.indexOf(".run(0, 1, shootCommand)"));
  });

  it("shows a message two commands share on each entry, and not again under Needs attention", () => {
    seed([{ id: "c1", leg: "gone", phase: "during", commandId: "intake" }, { id: "c2", leg: "gone", phase: "after", commandId: "intake" }]);
    const message = "Intake is at a waypoint that Pickup no longer has. Pick another waypoint for it, or the whole drive.";
    const issues = ["c1", "c2"].map((id) => ({ nodeId: "d1", code: "missing_leg", path: `nodes.d1.commands.${id}`, runCommand: id, message }));
    const errors = vi.spyOn(console, "error").mockImplementation(() => undefined);
    render(<AutoPage issues={issues} />);
    selectStep("d1");
    // the inspector shows it on each entry, not again under Needs attention.
    expect(screen.queryByTestId("step-issues")).toBeNull();
    for (const id of ["c1", "c2"]) expect(within(screen.getByTestId(`run-command-${id}`)).getByRole("img", { name: message })).toBeInTheDocument();
    expect(errors).not.toHaveBeenCalled();
    errors.mockRestore();
  });

  it("closes the open command when its step is deleted, by an edit or by redo", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }]);
    act(() => useAutoEditorStore.getState().selectRunCommand("c1"));
    act(() => { useAutoEditorStore.getState().removeNodeAt("d1"); });
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands).toHaveLength(1);
    act(() => useAutoEditorStore.getState().selectRunCommand("c1"));
    act(() => useAutoEditorStore.getState().redo());
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
  });

  it("hands focus back to an entry whose editor closes while focus is in it", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }]);
    render(<AutoPage outline={false} />);
    act(() => useAutoEditorStore.getState().selectRunCommand("c1", true));
    expect(document.activeElement).toBe(screen.getByRole("combobox", { name: "waypoint" }));
    act(() => useAutoEditorStore.getState().selectRunCommand(null));
    expect(document.activeElement).toBe(section().getByRole("button", { name: "Edit Intake" }));
  });

  it("keeps a step's commands open to read while the code does not parse, their editors read-only", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }]);
    render(<AutoPage outline={false} />);
    selectStep("d1");
    act(() => useAutoEditorStore.getState().setCodeBlocked(true));
    const entry = section().getByRole("button", { name: "Edit Intake" });
    expect(entry).toBeEnabled();
    fireEvent.click(entry);
    expect(entry).toHaveAttribute("aria-expanded", "true");
    const editor = screen.getByRole("group", { name: "Intake, While driving" });
    expect(editor).toBeDisabled();
    expect(within(editor).getByRole("combobox", { name: "command" })).toHaveTextContent("Intake");
    expect(within(screen.getByTestId("run-command-c1")).getByRole("button", { name: /^Remove / })).toBeDisabled();
    expect(screen.getByRole("button", { name: "add command to the whole drive" })).toBeDisabled();
    // the step's own settings stay off.
    expect(screen.getByRole("combobox", { name: "Path" })).toBeDisabled();
  });
});

describe("a drive's Ending early", () => {
  beforeEach(() => seed());

  const ending = () => within(screen.getByTestId("drive-ending"));
  const open = () => {
    const trigger = ending().getAllByRole("button")[0];
    if (trigger.getAttribute("aria-expanded") === "false") fireEvent.click(trigger);
  };

  it("writes End when, Give up after and Run on failure as the whole drive's entries, kept out of Waypoint commands", () => {
    renderStep("d2");
    open();
    selectOption(ending().getByRole("combobox", { name: "End when" }), "sensor:note");
    fireEvent.change(ending().getByLabelText("Give up after"), { target: { value: "8" } });
    fireEvent.blur(ending().getByLabelText("Give up after"));
    selectOption(ending().getByRole("combobox", { name: "Run on failure" }), "shoot");
    expect(drive("d2").commands).toEqual([
      { id: expect.any(String), phase: "endWhen", untilSensor: "note" },
      { id: expect.any(String), phase: "giveUpAfter", seconds: 8 },
      { id: expect.any(String), phase: "onFailure", commandId: "shoot" },
    ]);
    // nothing opens in the list, which leaves these to the block.
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
    expect(screen.getByTestId("step-run-commands-empty")).toBeInTheDocument();
    expect(screen.getByRole("button", { name: /^Ending early/ })).toHaveTextContent("3");
    // a new whole-drive command offers only the phases that run a command.
    fireEvent.click(screen.getByRole("button", { name: "add command to the whole drive" }));
    const phases = selectOptions(screen.getByRole("combobox", { name: "when" }));
    expect(phases.map((option) => option.getAttribute("data-value"))).toEqual(["before", "during", "at", "after"]);
    ["Before leaving", "While driving", "At", "After arriving"].forEach((name, index) => expect(phases[index]).toHaveAccessibleName(name));
  });

  it("removes a row's entry when it is set back to nothing, one undo step each", () => {
    seed([], [{ id: "u", phase: "endWhen", untilSensor: "note" }, { id: "t", phase: "giveUpAfter", seconds: 3 }, { id: "f", phase: "onFailure", commandId: "intake" }]);
    renderStep("d2");
    expect(screen.getByRole("button", { name: /^Ending early/ })).toHaveAttribute("aria-expanded", "true");
    selectOption(ending().getByRole("combobox", { name: "Run on failure" }), "");
    fireEvent.change(ending().getByLabelText("Give up after"), { target: { value: "" } });
    fireEvent.blur(ending().getByLabelText("Give up after"));
    selectOption(ending().getByRole("combobox", { name: "End when" }), "");
    expect(drive("d2").commands ?? []).toEqual([]);
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d2").commands).toEqual([{ id: "u", phase: "endWhen", untilSensor: "note" }]);
  });

  it("counts its set rows in its head, apart from the Waypoint commands count", () => {
    seed([{ id: "c1", phase: "during", commandId: "intake" }, { id: "u", phase: "endWhen", untilSensor: "note" }, { id: "t", phase: "giveUpAfter", seconds: 3 }]);
    renderStep("d1");
    expect(screen.getByRole("button", { name: /^Ending early/ })).toHaveTextContent(/^Ending early2$/);
    expect(commandsHead()).toHaveTextContent(/^Waypoint commands1$/);
  });

  it("generates the drive's endWhen, giveUpAfter and runOnFailure in each language, and reads them back", async () => {
    const { parseAutoCode } = await import("../../code/lowerSetlist");
    const { authoredRegion } = await import("../../code/emit");
    const { buildSensorLookup } = await import("../bindings/sensorLookup");
    renderStep("d2");
    open();
    selectOption(ending().getByRole("combobox", { name: "End when" }), "sensor:note");
    fireEvent.change(ending().getByLabelText("Give up after"), { target: { value: "8" } });
    fireEvent.blur(ending().getByLabelText("Give up after"));
    selectOption(ending().getByRole("combobox", { name: "Run on failure" }), "shoot");
    const document = useAutoEditorStore.getState().auto!;
    const { paths } = useProjectStore.getState();
    const { commands, sensors } = useBindingsStore.getState().bindings;
    const namedCommands = buildNamedCommandLookup(commands), sensorLookup = buildSensorLookup(sensors);
    const expected = {
      java: [".drive(bare)", ".endWhen(hasNote)", ".giveUpAfter(Seconds.of(8))", ".runOnFailure(shootCommand)"],
      python: [".drive(bare)", ".end_when(has_note)", ".give_up_after(8)", ".run_on_failure(shoot_command)"],
      cpp: [".drive(bare)", ".end_when(hasNote)", ".give_up_after(8)", ".run_on_failure(Shoot)"],
    };
    for (const lang of ["java", "python", "cpp"] as const) {
      const result = generateRoutineSource(document, lang, { composer: (id) => paths[id], setlist: () => undefined, namedCommands, sensors: sensorLookup });
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      const text = authoredRegion(result.value.regions).text;
      for (const call of expected[lang]) expect(text).toContain(call);
      const parsed = parseAutoCode(text, lang, { current: document, paths, autos: {}, commands: namedCommands, sensors: sensorLookup });
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.root).toEqual(document.root);
    }
  });
});

describe("a drive's Ending early issues", () => {
  it.each([
    { entry: { phase: "endWhen", untilSensor: "note" }, words: "end condition, Has note" },
    { entry: { phase: "giveUpAfter", seconds: 6 }, words: "time limit, 6 s" },
    { entry: { phase: "onFailure", commandId: "intake" }, words: "fallback command, Intake" },
  ] satisfies { entry: Omit<RunCommand, "id">; words: string }[])("distinguishes duplicate $entry.phase removals with X icons", ({ entry, words }) => {
    const commands = ["first", "second", "third"].map((id) => ({ id, ...entry }));
    seed(commands);
    renderStep();
    for (const position of [1, 2]) {
      const label = `Remove ${words} (extra ${position})`;
      const button = screen.getByRole("button", { name: label });
      expect(button).toHaveAttribute("title", label);
      expect(button).toHaveStyle({ padding: "0px 10px" });
      const icon = button.querySelector('[data-icon="close"]');
      expect(icon).toHaveAttribute("aria-hidden", "true");
      expect(icon).toHaveStyle({ width: "14px", height: "14px" });
      expect(icon?.querySelector("svg")).toBeInTheDocument();
    }
    fireEvent.click(screen.getByRole("button", { name: `Remove ${words} (extra 1)` }));
    expect(drive("d1").commands).toEqual([commands[0], commands[2]]);
    expect(screen.queryByTestId("drive-ending-extra-second")).toBeNull();
    expect(within(screen.getByTestId("drive-ending-extra-third")).getByRole("button", { name: `Remove ${words} (extra 1)` })).toBeInTheDocument();
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands).toEqual(commands);
  });

  it("shows an ending entry's issue in the section, which opens for it", () => {
    seed([{ id: "f", phase: "onFailure", commandId: "intake" }]);
    renderStep("d1", [{ nodeId: "d1", code: "run_command_drives", path: "nodes.d1.commands.f", runCommand: "f",
      message: "Intake drives the robot, so it cannot be the fallback of a drive." }]);
    const section = within(screen.getByTestId("drive-ending"));
    expect(screen.getByRole("button", { name: /^Ending early/ })).toHaveAttribute("aria-expanded", "true");
    expect(section.getByRole("alert")).toHaveTextContent("Intake drives the robot");
    expect(screen.getByRole("combobox", { name: "Run on failure" })).toBeInTheDocument();
  });

  it("lists every extra ending entry a loaded step holds with the issue the checks give it, and removes one in one step", () => {
    seed([
      { id: "t1", phase: "giveUpAfter", seconds: 4 },
      { id: "t2", phase: "giveUpAfter", seconds: 6 },
      { id: "f1", phase: "onFailure", commandId: "intake" },
      { id: "f2", phase: "onFailure", commandId: "shoot" },
    ]);
    const issues = runCommandIssues(drive("d1"), { namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands),
      language: "java", path: useProjectStore.getState().paths.pickup }).map((issue) => ({ ...issue, nodeId: "d1" }));
    // the checks attach each duplicate's issue to the second entry, which no row edits.
    expect(issues.map((issue) => issue.runCommand).sort()).toEqual(["f2", "t2"]);
    renderStep("d1", issues);
    const section = within(screen.getByTestId("drive-ending"));
    expect(screen.getByRole("button", { name: /^Ending early/ })).toHaveAttribute("aria-expanded", "true");
    expect(section.getAllByRole("alert").map((alert) => alert.textContent)).toEqual([...new Set(issues.map((issue) => issue.message))]);
    expect(section.getByTestId("drive-ending-extra-t2")).toHaveTextContent("Another time limit, 6 s");
    expect(section.getByTestId("drive-ending-extra-f2")).toHaveTextContent("Another fallback command, Shoot");
    // the rows edit the first entry of each.
    expect(section.getByLabelText("Give up after")).toHaveValue("4");
    fireEvent.click(section.getByRole("button", { name: "Remove time limit, 6 s (extra 1)" }));
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["t1", "f1", "f2"]);
    act(() => useAutoEditorStore.getState().undo());
    expect(drive("d1").commands!.map((entry) => entry.id)).toEqual(["t1", "t2", "f1", "f2"]);
  });
});
