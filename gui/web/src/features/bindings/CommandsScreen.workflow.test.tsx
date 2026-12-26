import { selectOption } from "../../test/select";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { openCommands } from "../../app/router";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { CommandsScreen } from "./CommandsScreen";
import { COLLECT_BALLS } from "../../code/testFixtures";

vi.mock("../robot/RobotDiagram", () => ({ RobotDiagram: ({ extension }: { extension: unknown }) => <output data-testid="extension-preview">{JSON.stringify(extension)}</output> }));

beforeEach(() => {
  localStorage.clear();
  sessionStorage.clear();
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [] }, hydrated: true });
  useProjectStore.setState({ autos: {}, paths: {}, hydrated: true });
  useEditorStore.setState({ screen: { view: "home" } });
  useBindingEditorStore.setState({ creating: null });
  useSettingsStore.setState({ defaultLang: "java" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

function draft() {
  openCommands();
  useBindingEditorStore.getState().start("command");
  render(<CommandsScreen />);
}

function submit() {
  return screen.getAllByRole("button", { name: "Add command" }).at(-1)!;
}

function effect(kind = "set") {
  selectOption(screen.getByLabelText("Command effect"), kind);
}

describe("Command editor drafts", () => {
  it("edits a full command before saving and cancels without creating data", () => {
    draft();
    expect(screen.queryByRole("dialog")).toBeNull();
    const header = screen.getByRole("form", { name: "New command" });
    expect(within(header).getByRole("button", { name: "Add command" })).toBeDisabled();
    expect(within(header).getByRole("button", { name: "Cancel" })).toBeInTheDocument();
    expect(screen.getByLabelText("Command label")).toHaveFocus();
    // a new command leaves the drivetrain alone until said otherwise.
    expect(within(screen.getByRole("radiogroup", { name: "Drives robot" })).getByRole("radio", { name: "No" })).toBeChecked();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Score" } });
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Drives robot" })).getByRole("radio", { name: "Yes" }));
    effect("clear");
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    expect(useBindingEditorStore.getState().creating).toBeNull();
  });

  it("allows planning without a code reference but blocks invalid nonblank references", () => {
    draft();
    expect(submit()).toBeDisabled();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: " Score " } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "robot.score()" } });
    expect(submit()).toBeDisabled();
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "" } });
    expect(submit()).toBeEnabled();
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Drives robot" })).getByRole("radio", { name: "Yes" }));
    effect("clear");
    fireEvent.click(submit());
    expect(useBindingsStore.getState().bindings.commands).toEqual([expect.objectContaining({
      label: "Score", codeRefs: { java: "score", python: "score", cpp: "makeScore" }, driveOwnership: "drivetrain", effect: { kind: "clear" },
    })]);
    expect(useBindingEditorStore.getState().creating).toBeNull();
  });

  it("requires an explicit footprint and starts custom dimensions at zero", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "existing", name: "Existing", extension: { frontM: 0.8, backM: 0, leftM: 0, rightM: 0 } }] } });
    draft();
    expect(screen.queryByRole("region", { name: "Robot footprint preview" })).toBeNull();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Deploy" } });
    effect();
    expect(screen.getByLabelText("Extension")).toHaveValue("");
    expect(screen.queryByRole("region", { name: "Robot footprint preview" })).toBeNull();
    expect(submit()).toBeDisabled();
    selectOption(screen.getByLabelText("Extension"), "inline");
    expect(screen.getByRole("img", { name: "Deploy footprint preview" })).toBeInTheDocument();
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify({ frontM: 0, backM: 0, leftM: 0, rightM: 0 }));
    expect(screen.getByLabelText("Front extension")).toHaveValue("0");
    fireEvent.change(screen.getByLabelText("Front extension"), { target: { value: "0.75" } });
    fireEvent.blur(screen.getByLabelText("Front extension"));
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify({ frontM: 0.75, backM: 0, leftM: 0, rightM: 0 }));
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    fireEvent.click(submit());
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "set", target: { inline: { frontM: 0.75, backM: 0, leftM: 0, rightM: 0 } } });
  });

  it("shows only explicitly selected footprint dimensions and does not imply a robot implementation", () => {
    const dimensions = { frontM: 0.4, backM: 0.1, leftM: 0.2, rightM: 0 };
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "intake", name: "Intake", extension: dimensions }] } });
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Deploy" } });
    expect(screen.queryByText("Needed for Java export")).toBeNull();
    expect(screen.getByLabelText("Java code name")).toHaveAttribute("placeholder", "deploy");
    expect(screen.queryByLabelText("Java declaration")).toBeNull();
    expect(screen.queryByRole("button", { name: "Copy" })).toBeNull();
    expect(screen.queryByRole("region", { name: "Robot footprint preview" })).toBeNull();
    effect("transient");
    selectOption(screen.getByLabelText("Extension"), "ref:intake");
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify(dimensions));
    effect("clear");
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify({ frontM: 0, backM: 0, leftM: 0, rightM: 0 }));
    effect("none");
    expect(screen.queryByRole("region", { name: "Robot footprint preview" })).toBeNull();
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
  });

  it("creates a named extension inline and retains the command draft", () => {
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Deploy" } });
    effect("transient");
    selectOption(screen.getByLabelText("Extension"), "new");
    expect(screen.queryByRole("dialog")).toBeNull();
    fireEvent.change(screen.getByLabelText("New extension name"), { target: { value: "Intake" } });
    fireEvent.change(screen.getByLabelText("New Front extension"), { target: { value: "0.45" } });
    fireEvent.blur(screen.getByLabelText("New Front extension"));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    expect(submit()).toBeDisabled();
    fireEvent.click(screen.getByRole("button", { name: "Create extension" }));
    const extension = useRobotStore.getState().config.extensions![0];
    expect(extension).toMatchObject({ name: "Intake", extension: { frontM: 0.45, backM: 0, leftM: 0, rightM: 0 } });
    expect(screen.getByLabelText("Extension")).toHaveValue(`ref:${extension.id}`);
    expect(screen.getByLabelText("Command label")).toHaveValue("Deploy");
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    fireEvent.click(submit());
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "transient", target: { ref: extension.id } });
  });

  it("cancels a new extension without changing a previously selected target", () => {
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Deploy" } });
    effect();
    selectOption(screen.getByLabelText("Extension"), "inline");
    selectOption(screen.getByLabelText("Extension"), "new");
    fireEvent.change(screen.getByLabelText("New extension name"), { target: { value: "Abandoned" } });
    fireEvent.click(screen.getByRole("button", { name: "Cancel extension" }));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    expect(screen.getByLabelText("Extension")).toHaveValue("inline");
    expect(submit()).toBeEnabled();
  });

  it("rejects duplicate names and restores the existing selection after cancellation", () => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "score", label: "Score", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "score", python: "", cpp: "" },
    }] } });
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: " Score " } });
    expect(submit()).toBeDisabled();
    fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
    expect(screen.getByLabelText("Command label")).toHaveValue("Score");
    expect(useBindingsStore.getState().bindings.commands).toHaveLength(1);
    act(() => openCommands("missing"));
    expect(screen.getByRole("heading", { name: "Command not found" })).toBeInTheDocument();
    expect(within(screen.getByRole("main")).queryByLabelText("Command label")).toBeNull();
  });

  it("keeps an existing effect valid until a complete new footprint is selected", () => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "deploy", label: "Deploy", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "deploy", python: "", cpp: "" },
    }] } });
    openCommands("deploy");
    render(<CommandsScreen />);
    effect("transient");
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "none" });
    expect(screen.getByLabelText("Command effect")).toHaveValue("transient");
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Deploy intake" } });
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "none" });
    selectOption(screen.getByLabelText("Extension"), "inline");
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "transient", target: { inline: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } } });
  });

  it("supports Escape cancellation with focus restoration and Enter confirmation", () => {
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Discard" } });
    fireEvent.keyDown(screen.getByLabelText("Command label"), { key: "Escape" });
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    expect(screen.getByRole("button", { name: "New command" })).toHaveFocus();
    fireEvent.click(screen.getByRole("button", { name: "New command" }));
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Saved" } });
    fireEvent.keyDown(screen.getByLabelText("Command label"), { key: "Enter" });
    expect(useBindingsStore.getState().bindings.commands[0].label).toBe("Saved");
  });

  it("validates references retained across project language changes", () => {
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Score" } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "robot.score()" } });
    act(() => useSettingsStore.setState({ defaultLang: "python" }));
    fireEvent.change(screen.getByLabelText("Python code name"), { target: { value: "score_command" } });
    expect(submit()).toBeDisabled();
    act(() => useSettingsStore.setState({ defaultLang: "java" }));
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "score" } });
    fireEvent.click(submit());
    expect(useBindingsStore.getState().bindings.commands[0].codeRefs).toEqual({ java: "score", python: "score_command", cpp: "makeScore" });
  });
});

describe("Command editor cost", () => {
  it("builds the command lookup once while the label is being typed", async () => {
    const lookup = await import("./commandLookup");
    useBindingsStore.setState({ bindings: { version: 1, commands: [
      { id: "cmd-a", label: "Intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "intake" } },
      { id: "cmd-b", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "shoot", python: "shoot", cpp: "shoot" } },
    ], sensors: [] }, hydrated: true, migrationError: null });
    draft();
    const build = vi.spyOn(lookup, "buildNamedCommandLookup");
    for (const value of ["S", "Sc", "Sco"]) {
      fireEvent.change(screen.getByLabelText("Command label"), { target: { value } });
    }
    expect(build.mock.calls.length).toBeLessThanOrEqual(1);
    build.mockRestore();
  });
});

it.each(["java", "python", "cpp"] as const)("keeps reserved and malformed %s names out of new commands", (language) => {
  useSettingsStore.setState({ defaultLang: language });
  draft();
  fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Team command" } });
  for (const name of ["class", "robot.command()", "1command", "has space"]) {
    const field = `${{ java: "Java", python: "Python", cpp: "C++" }[language]} code name`;
    fireEvent.change(screen.getByLabelText(field), { target: { value: name } });
    expect(screen.getByLabelText(field)).toHaveAttribute("aria-invalid", "true");
    expect(submit()).toBeDisabled();
    fireEvent.submit(screen.getByRole("form", { name: "New command" }));
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
  }
});

describe("command names and path aliases", () => {
  const intake = { id: "intake", label: "Intake", effect: { kind: "none" as const }, driveOwnership: "none" as const,
    codeRefs: { java: "intake()", python: "intake()", cpp: "makeIntake" } };
  const pathUsing = (name: string) => ({ ...structuredClone(COLLECT_BALLS), id: "p1", name: "P1",
    waypoints: COLLECT_BALLS.waypoints.map((waypoint, index) => index === 1 ? { ...waypoint, events: [{ id: "e1", name, phase: "during" as const }] } : waypoint) });

  it("refuses a new command named like the alias a path keeps for a renamed command", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [intake], sensors: [] } });
    useProjectStore.setState({ paths: { p1: pathUsing("Intake") } });
    openCommands("intake");
    const view = render(<CommandsScreen />);
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Grab" } });
    view.unmount();
    expect(useBindingsStore.getState().bindings.commands[0]).toMatchObject({ label: "Grab", name: "Intake" });
    draft();
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Intake" } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "spinUp()" } });
    expect(screen.getByRole("status")).toHaveTextContent("This name is already used by another command.");
    expect(submit()).toBeDisabled();
    fireEvent.submit(screen.getByRole("form", { name: "New command" }));
    expect(useBindingsStore.getState().bindings.commands.map((command) => command.label)).toEqual(["Grab"]);
  });

  it("keeps a rename to a name in use out of Library until the name is free", () => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [intake,
      { ...intake, id: "grab", label: "Grab", name: "Feed", codeRefs: { java: "grab()", python: "grab()", cpp: "makeGrab" } }] } });
    openCommands("intake");
    render(<CommandsScreen />);
    for (const taken of ["Grab", "Feed", " "]) {
      fireEvent.change(screen.getByLabelText("Command label"), { target: { value: taken } });
      expect(screen.getByLabelText("Command label")).toHaveValue(taken);
      expect(screen.getByRole("status")).toHaveTextContent(taken.trim() ? "already used" : "name is required");
      expect(useBindingsStore.getState().bindings.commands[0].label).toBe("Intake");
    }
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Grabber" } });
    expect(useBindingsStore.getState().bindings.commands[0].label).toBe("Grabber");
    expect(screen.queryByRole("status")).toBeNull();
  });
});
