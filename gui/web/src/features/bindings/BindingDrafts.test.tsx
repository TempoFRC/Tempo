import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { openExtensions, openSensors } from "../../app/router";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { SensorsScreen } from "./SensorsScreen";
import { ExtensionsScreen } from "./ExtensionsScreen";

vi.mock("../robot/RobotDiagram", () => ({ RobotDiagram: ({ extension }: { extension: unknown }) => <output data-testid="extension-preview">{JSON.stringify(extension)}</output> }));

beforeEach(() => {
  localStorage.clear();
  useBindingEditorStore.getState().finish();
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null, recoveryRequired: false, replacementPending: false });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ defaultLang: "java" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

describe("Sensor drafts", () => {
  it("creates a planning-only sensor in place with no code reference", () => {
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    expect(screen.queryByRole("dialog")).toBeNull();
    const header = screen.getByRole("form", { name: "New sensor" });
    expect(within(header).getByRole("button", { name: "Add sensor" })).toBeDisabled();
    expect(within(header).getByRole("button", { name: "Cancel" })).toBeInTheDocument();
    expect(screen.queryByRole("region", { name: "Where used" })).toBeNull();
    expect(screen.queryByRole("region", { name: "Robot footprint preview" })).toBeNull();
    expect(screen.getByLabelText("Sensor label")).toHaveFocus();
    expect(screen.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    fireEvent.change(screen.getByLabelText("Sensor label"), { target: { value: "  Hopper full  " } });
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Add sensor" }));
    // a sensor added with only a name gets code names spelled from it, so it exports at once.
    expect(useBindingsStore.getState().bindings.sensors).toEqual([{ id: expect.stringMatching(/^sensor-/), label: "Hopper full", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" } }]);
    expect(useBindingEditorStore.getState().creating).toBeNull();
    expect(screen.getByLabelText("Sensor label")).toHaveValue("Hopper full");
  });

  it("blocks invalid code and duplicate names without persisting a draft", () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [{ id: "taken", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "" } }] } });
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    fireEvent.change(screen.getByLabelText("Sensor label"), { target: { value: " Hopper full " } });
    expect(screen.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    fireEvent.change(screen.getByLabelText("Sensor label"), { target: { value: "At target" } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "robot.atTarget()" } });
    expect(screen.getByRole("button", { name: "Add sensor" })).toBeDisabled();
    fireEvent.submit(screen.getByRole("form", { name: "New sensor" }));
    expect(useBindingsStore.getState().bindings.sensors).toHaveLength(1);
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "atTarget" } });
    fireEvent.submit(screen.getByRole("form", { name: "New sensor" }));
    expect(useBindingsStore.getState().bindings.sensors[1]).toMatchObject({ label: "At target", codeRefs: { java: "atTarget" } });
  });

  it("discards canceled drafts and retains existing sensor metadata", () => {
    const existing = { id: "hopper", label: "Hopper", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" }, legacy: { documentId: "machine", sensorId: "old", predicate: "getHopper()", unverified: true as const } };
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [existing] } });
    openSensors(existing.id);
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    fireEvent.change(screen.getByLabelText("Sensor label"), { target: { value: "Canceled" } });
    fireEvent.keyDown(screen.getByLabelText("Sensor label"), { key: "Escape" });
    expect(useBindingsStore.getState().bindings.sensors).toEqual([existing]);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    expect(screen.getByLabelText("Sensor label")).toHaveValue("");
    fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
    expect(useBindingsStore.getState().bindings.sensors).toEqual([existing]);
    expect(screen.queryByText("getHopper()")).toBeNull();
    expect(useBindingsStore.getState().bindings.sensors[0].legacy).toEqual(existing.legacy);
  });

  it("preserves draft references when the project language changes", () => {
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New sensor" }));
    fireEvent.change(screen.getByLabelText("Sensor label"), { target: { value: "Ready" } });
    fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "ready" } });
    act(() => useSettingsStore.setState({ defaultLang: "python" }));
    fireEvent.change(screen.getByLabelText("Python code name"), { target: { value: "is_ready" } });
    fireEvent.click(screen.getByRole("button", { name: "Add sensor" }));
    expect(useBindingsStore.getState().bindings.sensors[0].codeRefs).toEqual({ java: "ready", python: "is_ready", cpp: "ready" });
  });
});

describe("Extension drafts", () => {
  it("edits every dimension and previews the full footprint before adding", () => {
    openExtensions();
    render(<ExtensionsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New extension" }));
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(screen.getByLabelText("Extension name")).toHaveFocus();
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify({ frontM: 0, backM: 0, leftM: 0, rightM: 0 }));
    fireEvent.change(screen.getByLabelText("Extension name"), { target: { value: " Intake " } });
    for (const [label, value] of [["Front", "0.6"], ["Back", "0.1"], ["Left", "0.2"], ["Right", "0.3"]]) {
      fireEvent.change(screen.getByLabelText(`${label} extension`), { target: { value } });
      fireEvent.blur(screen.getByLabelText(`${label} extension`));
    }
    const dimensions = { frontM: 0.6, backM: 0.1, leftM: 0.2, rightM: 0.3 };
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify(dimensions));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Add extension" }));
    expect(useRobotStore.getState().config.extensions).toEqual([{ id: expect.stringMatching(/^ext-/), name: "Intake", extension: dimensions }]);
    expect(useBindingEditorStore.getState().creating).toBeNull();
  });

  it("cancels without saving dimensions and starts a fresh draft", () => {
    openExtensions();
    render(<ExtensionsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New extension" }));
    fireEvent.change(screen.getByLabelText("Extension name"), { target: { value: "Intake" } });
    fireEvent.change(screen.getByLabelText("Front extension"), { target: { value: "0.9" } });
    fireEvent.blur(screen.getByLabelText("Front extension"));
    fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "New extension" }));
    const draft = within(screen.getByRole("form", { name: "New extension" }));
    expect(draft.getByLabelText("Extension name")).toHaveValue("");
    expect(draft.getByLabelText("Front extension")).toHaveValue("0");
    expect(draft.getByRole("button", { name: "Add extension" })).toBeDisabled();
    fireEvent.keyDown(draft.getByLabelText("Extension name"), { key: "Escape" });
    expect(useBindingEditorStore.getState().creating).toBeNull();
  });
});
