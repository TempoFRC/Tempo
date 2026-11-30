import { useSettingsStore } from "../settings/settingsStore";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { openExtensions } from "../../app/router";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { ExtensionsScreen } from "./ExtensionsScreen";

vi.mock("../robot/RobotDiagram", () => ({ RobotDiagram: ({ extension }: { extension: unknown }) => <output data-testid="extension-preview">{JSON.stringify(extension)}</output> }));

beforeEach(() => {
  localStorage.clear();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null });
  openExtensions();
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

function add(name = "Intake deployed") {
  fireEvent.click(screen.getByRole("button", { name: "New extension" }));
  const dialog = within(screen.getByRole("complementary", { name: "Details" }));
  fireEvent.change(dialog.getByLabelText("Extension name"), { target: { value: name } });
  fireEvent.click(dialog.getByRole("button", { name: "Add extension" }));
}

describe("Extensions library", () => {
  it("adds only on confirmation and preserves empty libraries on cancel", () => {
    render(<ExtensionsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "New extension" }));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    expect(within(screen.getByRole("complementary", { name: "Details" })).getByRole("button", { name: "Add extension" })).toBeDisabled();
    fireEvent.change(screen.getByLabelText("Extension name"), { target: { value: "Intake deployed" } });
    fireEvent.keyDown(screen.getByLabelText("Extension name"), { key: "Escape" });
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    add("  Intake deployed  ");
    expect(useRobotStore.getState().config.extensions).toEqual([{ id: expect.stringMatching(/^ext-/), name: "Intake deployed", extension: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } }]);
    expect(screen.queryByText("Java project")).toBeNull();
    expect(screen.queryByRole("group", { name: "Reference filter" })).toBeNull();
    expect(screen.getByRole("heading", { name: "Intake deployed" })).toBeInTheDocument();
    expect(screen.getByRole("region", { name: "Used by commands" })).toHaveTextContent("Not used");
  });

  it("rejects duplicate names in the draft editor", () => {
    render(<ExtensionsScreen />);
    add();
    fireEvent.click(screen.getByRole("button", { name: "New extension" }));
    const dialog = within(screen.getByRole("complementary", { name: "Details" }));
    const input = dialog.getByLabelText("Extension name");
    expect(input).toHaveFocus();
    fireEvent.change(input, { target: { value: " Intake deployed " } });
    expect(dialog.getByRole("button", { name: "Add extension" })).toBeDisabled();
    fireEvent.keyDown(input, { key: "Enter" });
    expect(useRobotStore.getState().config.extensions).toHaveLength(1);
    fireEvent.click(dialog.getByRole("button", { name: "Cancel" }));
    expect(screen.queryByRole("dialog")).toBeNull();
  });

  it("edits finite nonnegative dimensions, previews them and persists stable IDs", async () => {
    render(<ExtensionsScreen />);
    add();
    const id = useRobotStore.getState().config.extensions![0].id;
    fireEvent.change(screen.getByLabelText("Extension name"), { target: { value: "Ground intake" } });
    for (const [label, value] of [["Front", "0.8"], ["Back", "0.1"], ["Left", "0.2"], ["Right", "0.4"]]) {
      fireEvent.change(screen.getByLabelText(`${label} extension`), { target: { value } });
      fireEvent.blur(screen.getByLabelText(`${label} extension`));
    }
    const edited = { id, name: "Ground intake", extension: { frontM: 0.8, backM: 0.1, leftM: 0.2, rightM: 0.4 } };
    expect(useRobotStore.getState().config.extensions).toEqual([edited]);
    expect(screen.getByTestId("extension-preview")).toHaveTextContent(JSON.stringify(edited.extension));
    fireEvent.change(screen.getByLabelText("Front extension"), { target: { value: "Infinity" } });
    fireEvent.blur(screen.getByLabelText("Front extension"));
    expect(useRobotStore.getState().config.extensions![0].extension.frontM).toBe(0.8);
    fireEvent.change(screen.getByLabelText("Back extension"), { target: { value: "-4" } });
    fireEvent.blur(screen.getByLabelText("Back extension"));
    expect(useRobotStore.getState().config.extensions![0].extension.backM).toBe(0);
    const saved = structuredClone(useRobotStore.getState().config);
    await act(async () => {
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false });
      await useRobotStore.getState().hydrate();
    });
    expect(useRobotStore.getState().config.extensions).toEqual(saved.extensions);
    expect(useBindingsStore.getState().bindings).toEqual({ version: 1, commands: [], sensors: [] });
  });

  it("warns before deleting referenced extensions without modifying commands", () => {
    render(<ExtensionsScreen />);
    add();
    const id = useRobotStore.getState().config.extensions![0].id;
    const command = { id: "intake-command", label: "Deploy intake", effect: { kind: "set" as const, target: { ref: id } }, driveOwnership: "none" as const, codeRefs: { java: "intake", python: "", cpp: "" } };
    act(() => useBindingsStore.setState({ bindings: { version: 1, commands: [command], sensors: [] } }));
    expect(screen.getByRole("region", { name: "Used by commands" })).toHaveTextContent("1 command");
    fireEvent.click(screen.getByRole("button", { name: "Delete Intake deployed" }));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("used by 1 command");
    expect(screen.getByRole("alertdialog")).toHaveTextContent("references unresolved");
    expect(screen.getByRole("button", { name: "Cancel" })).toHaveFocus();
    fireEvent.keyDown(screen.getByRole("button", { name: "Cancel" }), { key: "Escape" });
    expect(useRobotStore.getState().config.extensions).toHaveLength(1);
    expect(screen.getByRole("button", { name: "Delete Intake deployed" })).toHaveFocus();
    fireEvent.click(screen.getByRole("button", { name: "Delete Intake deployed" }));
    fireEvent.click(screen.getByRole("button", { name: "Delete extension permanently" }));
    expect(useRobotStore.getState().config.extensions).toEqual([]);
    expect(useBindingsStore.getState().bindings.commands).toEqual([command]);
    expect(useEditorStore.getState().screen).toEqual({ view: "extensions" });
  });

  it("counts the commands that use an extension in its row, and its tab leads to them", () => {
    render(<ExtensionsScreen />);
    add();
    const id = useRobotStore.getState().config.extensions![0].id;
    act(() => useBindingsStore.setState({ bindings: { version: 1, commands: [{ id: "deploy", label: "Deploy intake", effect: { kind: "transient", target: { ref: id } }, driveOwnership: "none", codeRefs: { java: "deploy", python: "", cpp: "" } }], sensors: [] } }));
    expect(screen.getByRole("option", { name: "Intake deployed" })).toHaveTextContent("Used in 1");
    expect(screen.getByRole("tab", { name: /^Commands/ })).toHaveTextContent("Commands1");
    fireEvent.click(screen.getByRole("tab", { name: /^Commands/ }));
    expect(useEditorStore.getState().screen).toEqual({ view: "commands" });
  });

  it("shows missing selections without editing another extension", () => {
    render(<ExtensionsScreen />);
    add();
    act(() => openExtensions("missing"));
    expect(screen.getByText("Extension not found")).toBeInTheDocument();
    expect(screen.queryByLabelText("Extension name")).toBeNull();
    expect(useRobotStore.getState().config.extensions).toHaveLength(1);
  });
});
