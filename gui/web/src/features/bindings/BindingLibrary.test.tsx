import { selectOption, selectOptions } from "../../test/select";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { CommandsScreen } from "./CommandsScreen";
import { SensorsScreen } from "./SensorsScreen";
import { openCommands, openSensors } from "../../app/router";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useProjectStore } from "../../workspace/projectStore";
import { validateAuto } from "../autos/validate";
import type { RunCommand, SetlistNode } from "../autos/tree";
import { buildNamedCommandLookup } from "./commandLookup";
import { useSettingsStore } from "../settings/settingsStore";
import { focusBindingAdd, footprintSummary } from "./BindingLibrary";
import { useBindingEditorStore } from "./bindingEditorStore";

vi.mock("../robot/RobotDiagram", () => ({ RobotDiagram: ({ extension }: { extension: unknown }) => <output data-testid="extension-preview">{JSON.stringify(extension)}</output> }));

beforeEach(() => {
  localStorage.clear();
  sessionStorage.clear();
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useProjectStore.setState({ autos: {}, paths: {}, hydrated: true });
  useEditorStore.setState({ screen: { view: "home" } });
  useSettingsStore.setState({ defaultLang: "java" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

function command(id: string, label: string, java: string, python = "") {
  return { id, label, effect: { kind: "none" as const }, driveOwnership: "unknown" as const, codeRefs: { java, python, cpp: "" } };
}

function link(label = "Score", reference = "scoreCommand") {
  fireEvent.click(screen.getByRole("button", { name: "New command" }));
  const dialog = within(screen.getByRole("complementary", { name: "Details" }));
  fireEvent.change(dialog.getByLabelText("Command label"), { target: { value: label } });
  fireEvent.change(dialog.getByLabelText("Java code name"), { target: { value: reference } });
  fireEvent.click(dialog.getByRole("button", { name: "Add command" }));
}

it("keeps the details on the right in one column with no resize edge, and lays the table out by tab", () => {
  useBindingsStore.setState({ bindings: { version: 1, commands: [command("ready", "Ready", "ready")], sensors: [] } });
  openCommands("ready");
  const before = useBindingsStore.getState().bindings;
  render(<CommandsScreen />);
  const details = screen.getByRole("complementary", { name: "Details" });
  expect(screen.queryByRole("separator")).toBeNull();
  expect(details).toContainElement(screen.getByRole("region", { name: "Where used" }));
  expect(details).toContainElement(screen.getByLabelText("Command label"));
  expect(screen.getByRole("tabpanel", { name: "Commands" })).toContainElement(screen.getByRole("listbox", { name: "Commands" }));
  expect(screen.queryByRole("listbox", { name: "Sensors" })).toBeNull();
  expect(useBindingsStore.getState().bindings).toBe(before);
});

describe("New and Cancel", () => {
  it("New starts a draft of the open tab's kind and Cancel hands focus back to New", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [command("ready", "Ready", "ready")], sensors: [] } });
    openCommands("ready");
    render(<CommandsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New command" }));
    expect(screen.getByLabelText("Command label")).toHaveFocus();
    expect(screen.getByRole("option", { name: "New command" })).toHaveAttribute("aria-selected", "true");
    expect(useBindingsStore.getState().bindings.commands).toHaveLength(1);
    fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
    expect(useBindingEditorStore.getState().creating).toBeNull();
    focusBindingAdd("command");
    expect(screen.getByRole("button", { name: "New command" })).toHaveFocus();
  });
});

describe("Command library", () => {
  it("keeps a Preview estimate per command, blank until set and cleared by a blank entry", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [command("ready", "Ready", "ready")], sensors: [] } });
    openCommands("ready");
    render(<CommandsScreen />);
    const estimate = screen.getByLabelText("Preview estimate");
    expect(estimate).toHaveValue("");
    expect(estimate).toHaveAttribute("placeholder", "None");
    fireEvent.change(estimate, { target: { value: "1.5" } });
    fireEvent.blur(estimate);
    expect(useBindingsStore.getState().bindings.commands[0].previewEstimateS).toBe(1.5);
    expect(estimate).toHaveValue("1.5");
    fireEvent.change(estimate, { target: { value: "" } });
    fireEvent.blur(estimate);
    expect(useBindingsStore.getState().bindings.commands[0]).not.toHaveProperty("previewEstimateS");
    expect(estimate).toHaveValue("");
  });

  it("links and edits a stable command without changing robot configuration", () => {
    const robot = structuredClone(useRobotStore.getState().config);
    openCommands();
    render(<CommandsScreen />);
    link();
    const id = useBindingsStore.getState().bindings.commands[0].id;
    expect(screen.getByRole("heading", { name: "Score" })).toBeInTheDocument();
    expect(screen.getByRole("radiogroup", { name: "Drives robot" })).toBeVisible();
    expect(screen.queryByTestId("robot-stub")).toBeNull();
    expect(screen.queryByRole("button", { name: "Advanced" })).toBeNull();
    expect(screen.queryByRole("heading", { name: "Robot code" })).toBeNull();
    expect(screen.queryByRole("heading", { name: "Planning behavior" })).toBeNull();
    expect(screen.queryByText("Reference set")).toBeNull();
    expect(useBindingsStore.getState().bindings.commands[0]).toMatchObject({ effect: { kind: "none" }, driveOwnership: "none" });
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Score" } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "scoreCommand" } });
    // every language's code name shows, each in its own highlighted field.
    expect(screen.getAllByLabelText(/code name$/).map((input) => input.closest(".code-input")?.getAttribute("data-language"))).toEqual(["java", "python", "cpp"]);
    fireEvent.change(screen.getByLabelText("Python code name"), { target: { value: "score_command" } });
    fireEvent.change(screen.getByLabelText("C++ code name"), { target: { value: "makeScore" } });
    const drives = within(screen.getByRole("radiogroup", { name: "Drives robot" }));
    expect(drives.getByRole("radio", { name: "No" })).toBeChecked();
    expect(screen.queryByRole("combobox", { name: "Drive ownership" })).toBeNull();
    // the three-way control can set Not specified again.
    for (const [name, value] of [["Yes", "drivetrain"], ["Not specified", "unknown"], ["No", "none"]]) {
      fireEvent.click(drives.getByRole("radio", { name }));
      expect(useBindingsStore.getState().bindings.commands[0].driveOwnership).toBe(value);
    }
    expect(useBindingsStore.getState().bindings.commands[0]).toMatchObject({ id, label: "Score", codeRefs: { java: "scoreCommand", python: "score_command", cpp: "makeScore" } });
    expect(useRobotStore.getState().config).toEqual(robot);
  });

  it("keeps named physical extensions in robot data while linking command effects", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "intake", name: "Intake", extension: { frontM: 0.4, backM: 0, leftM: 0, rightM: 0 } }] } });
    openCommands();
    render(<CommandsScreen />);
    link();
    selectOption(screen.getByLabelText("Command effect"), "transient");
    expect(useBindingsStore.getState().bindings.commands[0].effect.target).toBeUndefined();
    selectOption(screen.getByLabelText("Extension"), "ref:intake");
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "transient", target: { ref: "intake" } });
    expect(screen.queryByLabelText("Extension source")).toBeNull();
    expect(screen.getByLabelText("Extension")).toHaveValue("ref:intake");
    selectOption(screen.getByLabelText("Extension"), "inline");
    fireEvent.change(screen.getByLabelText("Front extension"), { target: { value: "0.75" } });
    fireEvent.blur(screen.getByLabelText("Front extension"));
    expect(useBindingsStore.getState().bindings.commands[0].effect.target).toMatchObject({ inline: { frontM: 0.75 } });
    expect(useRobotStore.getState().config.extensions![0].extension.frontM).toBe(0.4);
    selectOption(screen.getByLabelText("Command effect"), "clear");
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "clear" });
  });

  it("requires an explicit footprint choice when no named extension exists", () => {
    openCommands();
    render(<CommandsScreen />);
    link();
    selectOption(screen.getByLabelText("Command effect"), "set");
    expect(screen.getByLabelText("Extension")).toHaveValue("");
    selectOption(screen.getByLabelText("Extension"), "inline");
    expect(screen.getByLabelText("Extension")).toHaveTextContent("Custom dimensions");
    selectOption(screen.getByLabelText("Command effect"), "none");
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "none" });
    expect(screen.queryByLabelText("Extension")).toBeNull();
  });

  it("keeps missing extension references visible until a replacement is selected", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [{ id: "cmd", label: "Deploy", effect: { kind: "set", target: { ref: "missing" } }, driveOwnership: "none", codeRefs: { java: "deploy", python: "", cpp: "" } }], sensors: [] } });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "inline", name: "Intake", extension: { frontM: 0.4, backM: 0, leftM: 0, rightM: 0 } }] } });
    openCommands("cmd");
    render(<CommandsScreen />);
    expect(screen.getByLabelText("Extension")).toHaveValue("ref:missing");
    expect(selectOptions(screen.getByLabelText("Extension")).find((option) => option.textContent === "Missing extension"))
      .toHaveAttribute("aria-disabled", "true");
    expect(useBindingsStore.getState().bindings.commands[0].effect.target).toEqual({ ref: "missing" });
    selectOption(screen.getByLabelText("Extension"), "ref:inline");
    expect(useBindingsStore.getState().bindings.commands[0].effect.target).toEqual({ ref: "inline" });
    expect(screen.queryByText("Select an existing extension.")).toBeNull();
    selectOption(screen.getByLabelText("Extension"), "inline");
    expect(useBindingsStore.getState().bindings.commands[0].effect.target).toEqual({ inline: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } });
  });

  it("preserves path event and fallback aliases when renaming a command", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [{ id: "cmd", label: "intake", effect: { kind: "none" }, driveOwnership: "unknown", codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" } }], sensors: [] } });
    const path = { id: "p", name: "Pickup", createdAt: 1, updatedAt: 1, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 4,
      waypoints: [{ x: 0, y: 0, heading: "any" as const }, { x: 1, y: 0, heading: "any" as const,
        events: [{ id: "e", name: "intake", phase: "before" as const }], failCase: { timeoutSec: 2, command: "intake" } }] };
    useProjectStore.setState({ paths: { p: path } });
    openCommands("cmd");
    render(<CommandsScreen />);
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Run intake" } });
    expect(useBindingsStore.getState().bindings.commands[0]).toMatchObject({ name: "intake", label: "Run intake" });
    expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("1 path");
    expect(screen.queryByText("Pickup")).toBeNull();
    expect(useProjectStore.getState().paths.p.waypoints).toEqual(path.waypoints);
    fireEvent.click(screen.getByRole("button", { name: "Delete Run intake" }));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("used by 1 document");
  });

  it("counts an auto whose path drive runs the command, on a Check's side too", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [command("spin", "Spin up", "spinUp"), command("shoot", "Shoot", "shoot")], sensors: [] } });
    const auto = (id: string, name: string, children: SetlistNode[]) =>
      ({ id, name, createdAt: 1, updatedAt: 1, root: { id: "root", kind: "group" as const, type: "sequence" as const, children } });
    useProjectStore.setState({ autos: {
      side: auto("side", "Checked shot", [{ kind: "check", id: "k", condition: { kind: "matchTime", seconds: 5 }, yes: null,
        no: { kind: "composer", id: "n", composerId: "p", commands: [{ id: "r2", phase: "onFailure", commandId: "spin" }] } }]),
      path: auto("path", "Path shot", [{ kind: "composer", id: "d", composerId: "p", commands: [{ id: "r3", phase: "before", commandId: "spin" }] }]),
      other: auto("other", "Other", [{ kind: "composer", id: "o", composerId: "p", commands: [{ id: "r4", phase: "during", commandId: "shoot" }] }]),
    } });
    openCommands("spin");
    render(<CommandsScreen />);
    const uses = within(screen.getByRole("region", { name: "Where used" }));
    expect(uses.getByText("2 autos")).toBeInTheDocument();
    expect(uses.queryAllByRole("button")).toEqual([]);
  });

  it("warns before deletion and preserves unresolved Setlist references", () => {
    const command = { id: "cmd", label: "Intake", effect: { kind: "none" as const }, codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" }, driveOwnership: "none" as const };
    useBindingsStore.setState({ bindings: { version: 1, commands: [command], sensors: [] } });
    const auto = { id: "auto", name: "Scoring auto", createdAt: 1, updatedAt: 1, root: { id: "root", kind: "group" as const, type: "sequence" as const,
      children: [{ kind: "group" as const, id: "nested", type: "parallel" as const, children: [{ kind: "command" as const, id: "use-command", commandId: "cmd" }] }] } };
    useProjectStore.setState({ autos: { auto } });
    openCommands("cmd");
    render(<CommandsScreen />);
    expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("1 auto");
    expect(screen.getByRole("button", { name: "Delete Intake" })).toHaveAttribute("title",
      "Delete. 1 auto uses it; deleting this link leaves those references unresolved.");
    fireEvent.click(screen.getByRole("button", { name: "Delete Intake" }));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("used by 1 auto");
    expect(screen.getByRole("button", { name: "Cancel" })).toHaveFocus();
    fireEvent.keyDown(screen.getByRole("button", { name: "Cancel" }), { key: "Escape" });
    expect(useBindingsStore.getState().bindings.commands).toHaveLength(1);
    fireEvent.click(screen.getByRole("button", { name: "Delete Intake" }));
    fireEvent.click(screen.getByRole("button", { name: "Delete link permanently" }));
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    expect(useProjectStore.getState().autos.auto).toEqual(auto);
    expect(validateAuto(auto.root, { hostSetlistId: "auto", composerRoute: () => undefined,
      setlistRoot: () => undefined, namedCommands: buildNamedCommandLookup({ ...useRobotStore.getState().config, commands: [] }), language: "java" }))
      .toContainEqual(expect.objectContaining({ nodeId: "use-command", code: "missing_command" }));
  });
});

describe("Library overview", () => {
  it("shows each row's code name and usage count", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [
      { ...command("drive", "Aim", "aim"), driveOwnership: "drivetrain" as const, effect: { kind: "clear" as const } },
      command("idle", "Idle", "idle"),
    ], sensors: [{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "" } }] } });
    useProjectStore.setState({ autos: { auto: { id: "auto", name: "Two piece", createdAt: 1, updatedAt: 1, root: { id: "root", kind: "group", type: "sequence", children: [
      { kind: "command", id: "c", commandId: "drive" },
      { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "full" }, yes: null, no: null },
    ] } } } });
    openCommands("drive");
    render(<CommandsScreen />);
    const aim = screen.getByRole("option", { name: "Aim" });
    expect(aim).toHaveTextContent("aim");
    expect(aim).toHaveTextContent("Used in 1");
    expect(screen.queryByText("Two piece")).toBeNull();
    expect(screen.getByRole("option", { name: "Idle" })).toHaveTextContent("Not used");
    // the Drives and Footprint columns.
    expect(aim).toHaveTextContent("Yes");
    expect(aim).toHaveTextContent("Back to bumpers");
    expect(screen.getByRole("option", { name: "Idle" })).toHaveTextContent("Not specified");
    expect(within(screen.getByRole("radiogroup", { name: "Drives robot" })).getByRole("radio", { name: "Yes" })).toBeChecked();
    expect(screen.getByLabelText("Command effect")).toHaveValue("clear");
  });

  it("names an empty kind and starts its first entry", () => {
    openCommands();
    render(<CommandsScreen />);
    // the table names the empty kind once, with what a command is and how to add one behind its "?"; the details panel stays empty.
    expect(screen.getAllByText(/No commands yet/)).toHaveLength(1);
    expect(screen.getByText("No commands yet")).toHaveTextContent(/^No commands yet\?$/);
    expect(screen.getByRole("note", { name: "A command is a robot action an auto can run. Press New to add one." })).toBeInTheDocument();
    expect(screen.queryByRole("heading", { name: /No commands yet/ })).toBeNull();
    expect(screen.queryByText("Copy the generated line into the robot code.")).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "New command" }));
    expect(useBindingEditorStore.getState().creating).toBe("command");
    expect(screen.getByLabelText("Command label")).toHaveFocus();
  });

  it("names a deep link to a deleted entry", () => {
    openSensors("gone");
    render(<SensorsScreen />);
    expect(screen.getByRole("heading", { name: "Sensor not found" })).toBeInTheDocument();
  });
});

describe("Library outline", () => {
  it("titles the page Library with a tab for commands, sensors and extensions, each with its count", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [command("ready", "Ready", "ready")],
      sensors: [{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "" } }] } });
    openCommands("ready");
    render(<CommandsScreen />);
    expect(screen.getByRole("heading", { level: 1, name: "Library" })).toBeInTheDocument();
    const tabs = within(screen.getByRole("tablist", { name: "Library" }));
    expect(tabs.getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["Commands1", "Sensors1", "Extensions0"]);
    expect(tabs.getByRole("tab", { name: /^Commands/ })).toHaveAttribute("aria-selected", "true");
    fireEvent.click(tabs.getByRole("tab", { name: /^Sensors/ }));
    expect(useEditorStore.getState().screen).toEqual({ view: "sensors" });
  });

  it("searches code names and marks incomplete rows without a separate filter", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [
      command("good", "Full", "hopperFull"),
      command("missing", "Empty", "", "hopper_empty"),
      command("invalid", "Ready", "robot.ready()", "ready"),
      ...Array.from({ length: 4 }, (_, i) => command(`extra-${i}`, `Extra ${i}`, "extra")),
    ], sensors: [] } });
    openCommands("good");
    render(<CommandsScreen />);
    fireEvent.change(screen.getByLabelText("Search library"), { target: { value: "hopperFull" } });
    expect(screen.getByRole("option", { name: "Full" })).toBeInTheDocument();
    expect(screen.queryByRole("option", { name: "Empty" })).toBeNull();
    fireEvent.change(screen.getByLabelText("Search library"), { target: { value: "" } });
    expect(screen.queryByRole("button", { name: "Needs reference" })).toBeNull();
    expect(within(screen.getByRole("option", { name: "Full" })).queryByText("No code name")).toBeNull();
    expect(within(screen.getByRole("option", { name: "Empty" })).getByText("No code name")).toHaveClass("binding-row__code--empty");
    expect(within(screen.getByRole("option", { name: "Empty" })).getByText("No code name")).not.toHaveClass("binding-row__code--issue");
    expect(within(screen.getByRole("option", { name: "Ready" })).getByText("robot.ready()")).toHaveClass("binding-row__code--issue");
    expect(screen.getByLabelText("Command label")).toHaveValue("Full");
    act(() => useSettingsStore.setState({ defaultLang: "python" }));
    expect(within(screen.getByRole("option", { name: "Full" })).getByText("No code name")).toBeInTheDocument();
    expect(within(screen.getByRole("option", { name: "Empty" })).queryByText("No code name")).toBeNull();
  });

  it("creates unique IDs, filters entries and preserves the selected entry while filtering", () => {
    openCommands();
    render(<CommandsScreen />);
    link("New command", "firstCommand");
    link("New command 2", "secondCommand");
    const entries = useBindingsStore.getState().bindings.commands;
    expect(new Set(entries.map((entry) => entry.id)).size).toBe(2);
    expect(entries.map((entry) => entry.label)).toEqual(["New command", "New command 2"]);
    expect(screen.getByLabelText("Search library")).toHaveValue("");
    act(() => useBindingsStore.setState({ bindings: { ...useBindingsStore.getState().bindings,
      commands: [...entries, ...Array.from({ length: 5 }, (_, i) => command(`extra-${i}`, `Extra ${i}`, "extra"))] } }));
    fireEvent.change(screen.getByLabelText("Search library"), { target: { value: "command 2" } });
    expect(screen.queryByRole("option", { name: "New command" })).toBeNull();
    expect(screen.getByRole("option", { name: "New command 2" })).toHaveAttribute("aria-selected", "true");
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "New command" } });
    expect(screen.getByRole("status")).toHaveTextContent("already used");
  });

  it("shows a missing link for a stale deep link", () => {
    openCommands("missing");
    render(<CommandsScreen />);
    expect(screen.getByText("Command not found")).toBeTruthy();
  });

  it("surfaces persistence failures", () => {
    useBindingsStore.setState({ migrationError: "Storage quota exceeded" });
    openCommands();
    render(<CommandsScreen />);
    expect(screen.getByRole("alert")).toHaveTextContent("Storage quota exceeded");
  });
});

describe("Sensor library", () => {
  function sensor(id: string, label: string, java: string, python = "") {
    return { id, label, codeRefs: { java, python, cpp: "" } };
  }

  function linkSensor(label = "Hopper full", reference = "hopperFull") {
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    const dialog = within(screen.getByRole("complementary", { name: "Details" }));
    fireEvent.change(dialog.getByLabelText("Sensor label"), { target: { value: label } });
    fireEvent.change(dialog.getByLabelText("Java code name"), { target: { value: reference } });
    fireEvent.click(dialog.getByRole("button", { name: "Add sensor" }));
  }

  it("does not create empty links when opening or cancelling the creation dialog", () => {
    openSensors();
    render(<SensorsScreen />);
    screen.getByRole("button", { name: "New sensor" }).focus();
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    const dialog = within(screen.getByRole("complementary", { name: "Details" }));
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    expect(dialog.getByLabelText("Sensor label")).toHaveFocus();
    expect(dialog.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    fireEvent.change(dialog.getByLabelText("Sensor label"), { target: { value: "Ready" } });
    fireEvent.change(dialog.getByLabelText("Java code name"), { target: { value: "robot.isReady()" } });
    expect(dialog.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    fireEvent.keyDown(dialog.getByLabelText("Sensor label"), { key: "Escape" });
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    expect(screen.getByRole("button", { name: "New sensor" })).toHaveFocus();
  });

  it("marks the project's language among the code names and accepts Enter", () => {
    useSettingsStore.setState({ defaultLang: "python" });
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    const dialog = within(screen.getByRole("complementary", { name: "Details" }));
    expect(dialog.getByLabelText("Python code name").closest("[data-project-language]")).not.toBeNull();
    expect(dialog.getByLabelText("Java code name").closest("[data-project-language]")).toBeNull();
    fireEvent.change(dialog.getByLabelText("Sensor label"), { target: { value: " Hopper full " } });
    fireEvent.change(dialog.getByLabelText("Python code name"), { target: { value: "hopper_full" } });
    fireEvent.keyDown(dialog.getByLabelText("Python code name"), { key: "Enter" });
    // the languages not typed take the names Tempo spells from the label.
    expect(useBindingsStore.getState().bindings.sensors[0]).toMatchObject({ label: "Hopper full", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" } });
    expect(useEditorStore.getState().screen).toEqual({ view: "sensors", id: useBindingsStore.getState().bindings.sensors[0].id });
  });

  it("rejects duplicate labels before creating a link", () => {
    openSensors();
    render(<SensorsScreen />);
    linkSensor("Ready", "ready");
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    const dialog = within(screen.getByRole("complementary", { name: "Details" }));
    fireEvent.change(dialog.getByLabelText("Sensor label"), { target: { value: " Ready " } });
    fireEvent.change(dialog.getByLabelText("Java code name"), { target: { value: "otherReady" } });
    expect(dialog.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    expect(dialog.getByRole("status")).toHaveTextContent("already used");
    expect(useBindingsStore.getState().bindings.sensors).toHaveLength(1);
  });

  it("links independent language suppliers and flags expressions", () => {
    openSensors();
    render(<SensorsScreen />);
    linkSensor();
    const id = useBindingsStore.getState().bindings.sensors[0].id;
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "hasPiece()" } });
    expect(screen.getByLabelText("Java code name")).toHaveAttribute("aria-invalid", "false");
    fireEvent.change(screen.getByLabelText("Python code name"), { target: { value: "has_piece()" } });
    expect(screen.getByLabelText("Python code name")).toHaveAttribute("aria-invalid", "true");
    fireEvent.change(screen.getByLabelText("Python code name"), { target: { value: "has_piece" } });
    fireEvent.change(screen.getByLabelText("C++ code name"), { target: { value: "hasPiece" } });
    expect(useBindingsStore.getState().bindings.sensors[0]).toEqual({ id, label: "Hopper full", codeRefs: { java: "hasPiece()", python: "has_piece", cpp: "hasPiece" } });
    act(() => useSettingsStore.setState({ defaultLang: "java" }));
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "robot.hopper()" } });
    expect(screen.getByLabelText("Java code name")).toHaveAttribute("aria-invalid", "true");
    expect(screen.getByRole("status")).toHaveTextContent("no dots or spaces");
  });

  it("searches sensor code names and marks the ones missing this language's name", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [
      sensor("good", "Full", "hopperFull"),
      sensor("missing", "Empty", "", "hopper_empty"),
      ...Array.from({ length: 5 }, (_, i) => sensor(`extra-${i}`, `Extra ${i}`, "extra")),
    ] } });
    openSensors("good");
    render(<SensorsScreen />);
    fireEvent.change(screen.getByLabelText("Search library"), { target: { value: "hopperFull" } });
    expect(screen.getByRole("option", { name: "Full" })).toBeInTheDocument();
    expect(screen.queryByRole("option", { name: "Empty" })).toBeNull();
    fireEvent.change(screen.getByLabelText("Search library"), { target: { value: "" } });
    expect(within(screen.getByRole("option", { name: "Full" })).queryByText("No code name")).toBeNull();
    expect(within(screen.getByRole("option", { name: "Empty" })).getByText("No code name")).toBeInTheDocument();
    expect(screen.getByLabelText("Sensor label")).toHaveValue("Full");
  });

  it("counts the paths that end a leg on the sensor and leaves them unresolved on delete", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [sensor("full", "Hopper full", "hopperFull")] } });
    const waypoints = [{ x: 1, y: 1, heading: "any" as const }, { x: 2, y: 1, heading: "any" as const, untilSensor: "full" }];
    useProjectStore.setState({ paths: { intake: { id: "intake", name: "Intake run", createdAt: 0, updatedAt: 0,
      waypoints, maxV: 3, maxA: 3, maxC: 3, fieldLen: 16.54, fieldWid: 8.07 } } });
    openSensors("full");
    render(<SensorsScreen />);
    const uses = screen.getByRole("region", { name: "Where used" });
    expect(uses).toHaveTextContent("1 path");
    expect(within(uses).queryAllByRole("button")).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Delete Hopper full" }));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("used by 1 document");
    fireEvent.click(screen.getByRole("button", { name: "Delete link permanently" }));
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    expect(useProjectStore.getState().paths.intake.waypoints[1].untilSensor).toBe("full");
  });

  it("counts the autos whose path drive ends when the sensor reads true or runs a command at it", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [sensor("full", "Hopper full", "hopperFull"), sensor("seen", "Tag seen", "tagSeen")] } });
    const auto = (id: string, name: string, commands: RunCommand[]) => ({ id, name, createdAt: 1, updatedAt: 1,
      root: { id: "root", kind: "group" as const, type: "sequence" as const, children: [{ kind: "composer" as const, id: `d-${id}`, composerId: "p", commands }] } });
    useProjectStore.setState({ autos: {
      ends: auto("ends", "Ends on full", [{ id: "r1", phase: "endWhen", untilSensor: "full" }]),
      at: auto("at", "Runs at full", [{ id: "r2", phase: "at", at: { kind: "sensor", sensorId: "full" }, commandId: "" }]),
      other: auto("other", "Waits for a tag", [{ id: "r3", phase: "endWhen", untilSensor: "seen" }]),
    } });
    openSensors("full");
    render(<SensorsScreen />);
    const uses = within(screen.getByRole("region", { name: "Where used" }));
    expect(uses.getByText("2 autos")).toBeInTheDocument();
    expect(uses.queryAllByRole("button")).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Delete Hopper full" }));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("used by 2 autos");
  });

  it("shows a missing link for a stale deep link", () => {
    openSensors("missing");
    render(<SensorsScreen />);
    expect(screen.getByText("Sensor not found")).toBeTruthy();
  });

  it("keeps fields it does not edit, and imported declaration metadata, during edits", () => {
    const legacy = { documentId: "auto", sensorId: "old-ready", predicate: "robot.isReady()", unverified: true as const };
    const stored = { id: "ready", label: "Ready", codeRefs: { java: "", python: "", cpp: "" }, legacy, note: "from a later build" };
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [stored] } });
    openSensors("ready");
    render(<SensorsScreen />);
    expect(screen.queryByText("robot.isReady()")).toBeNull();
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "isReady" } });
    expect(useBindingsStore.getState().bindings.sensors[0]).toEqual({ ...stored, codeRefs: { java: "isReady", python: "ready", cpp: "ready" } });
  });
});

describe("Missing names and footprints", () => {
  it("flags a command missing its project-language name in the table and the details", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [
      { id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "" } },
    ], sensors: [] } });
    useSettingsStore.setState({ defaultLang: "cpp" });
    openCommands("intake");
    render(<CommandsScreen />);
    const row = screen.getByRole("option", { name: "Intake" });
    expect(row).toHaveAttribute("data-issue", "true");
    expect(row).toHaveTextContent("Intake · no C++ name");
    expect(screen.getByLabelText("C++ code name")).toHaveAttribute("placeholder", "missing");
    expect(screen.getByText("C++ CommandPtr factory name is missing. C++ autos that use Intake cannot be written.")).toBeInTheDocument();
    // another language's blank name is not flagged.
    act(() => useSettingsStore.setState({ defaultLang: "java" }));
    expect(screen.getByRole("option", { name: "Intake" })).not.toHaveAttribute("data-issue");
    expect(screen.queryByText(/name is missing/)).toBeNull();
  });

  it("summarizes a footprint effect in a few words", () => {
    const extensions = [{ id: "out", name: "Intake out", extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } }];
    expect(footprintSummary({ kind: "none" }, extensions)).toBe("\u2014");
    expect(footprintSummary({ kind: "clear" }, extensions)).toBe("Back to bumpers");
    expect(footprintSummary({ kind: "transient", target: { ref: "out" } }, extensions)).toBe("Intake out while running");
    expect(footprintSummary({ kind: "set", target: { ref: "out" } }, extensions)).toBe("Intake out until changed");
    expect(footprintSummary({ kind: "set", target: { inline: { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 } } }, extensions)).toBe("Custom size until changed");
    expect(footprintSummary({ kind: "set", target: { ref: "gone" } }, extensions)).toBe("Missing extension until changed");
  });
});
