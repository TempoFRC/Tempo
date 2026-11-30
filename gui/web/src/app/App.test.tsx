import { beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import App from "./App";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { openCommands, openExtensions, openSensors } from "./router";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { validateAuto } from "../features/autos/validate";
import { dismissClosestRemovals, noteClosestRemoval } from "../workspace/closestRemoval";

vi.mock("../features/home/HomeScreen", () => ({ HomeScreen: () => <button>Workspace editor</button> }));

beforeEach(() => {
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState({ screen: { view: "home" } });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useSettingsStore.setState({ defaultLang: "java" });
});

test("workspace replacement hides editing until publication completes", () => {
  render(<App />);
  expect(screen.getByRole("button", { name: "Workspace editor" })).toBeInTheDocument();
  act(() => useBindingsStore.setState({ replacementPending: true }));
  expect(screen.getByRole("status")).toHaveTextContent("Loading workspace");
  expect(screen.queryByRole("button", { name: "Workspace editor" })).toBeNull();
  act(() => useBindingsStore.setState({ replacementPending: false }));
  expect(screen.getByRole("button", { name: "Workspace editor" })).toBeInTheDocument();
});

test("the notice of closest spot items a load took out shows over any screen", () => {
  noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 1 });
  render(<App />);
  expect(screen.getByRole("status", { name: "Closest spot items removed" })).toHaveTextContent("auto \"Two Piece\": 1 closest spot step");
  expect(screen.getByRole("button", { name: "Workspace editor" })).toBeInTheDocument();
  act(dismissClosestRemovals);
  expect(screen.queryByRole("status", { name: "Closest spot items removed" })).toBeNull();
});

test("failed replacement keeps editing unavailable and exposes recovery", () => {
  useBindingsStore.setState({ recoveryRequired: true, migrationError: "Storage write failed" });
  render(<App />);
  expect(screen.getByRole("alert")).toHaveTextContent("Storage write failed");
  expect(screen.getByRole("button", { name: "Retry loading" })).toBeInTheDocument();
  expect(screen.queryByRole("button", { name: "Workspace editor" })).toBeNull();
});

test("the Library switches between its command, sensor and extension tabs and preserves focused command links", () => {
  useBindingsStore.setState({ bindings: { version: 1, commands: [
    { id: "score", label: "Score", codeRefs: { java: "score", python: "", cpp: "" }, effect: { kind: "none" }, driveOwnership: "none" },
    { id: "intake", label: "Intake", codeRefs: { java: "intake", python: "", cpp: "" }, effect: { kind: "set", target: { ref: "ext" } }, driveOwnership: "unknown" },
  ], sensors: [{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "" } }] } });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [
    { id: "ext", name: "Intake deployed", extension: { frontM: 0.4, backM: 0, leftM: 0, rightM: 0 } },
  ] } });
  openCommands("intake");
  render(<App />);
  expect(screen.getByLabelText("Command label")).toHaveValue("Intake");
  expect(screen.getByRole("heading", { name: "Library", level: 1 })).toBeInTheDocument();
  expect(screen.queryByRole("listbox", { name: "Sensors" })).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: /^Sensors/ }));
  fireEvent.click(within(screen.getByRole("listbox", { name: "Sensors" })).getByRole("option", { name: "Hopper full" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "sensors", id: "full" });
  expect(screen.getByTestId("sensors-screen")).toBeInTheDocument();
  expect(screen.getByLabelText("Sensor label")).toHaveValue("Hopper full");
  fireEvent.click(screen.getByRole("tab", { name: /^Extensions/ }));
  fireEvent.click(within(screen.getByRole("listbox", { name: "Extensions" })).getByRole("option", { name: "Intake deployed" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "extensions", id: "ext" });
  expect(within(screen.getByRole("option", { name: "Intake deployed" })).getByTitle("Used in 1")).toHaveTextContent("1");
  expect(screen.getByTestId("extensions-screen")).toBeInTheDocument();
  expect(screen.queryByRole("group", { name: "Reference filter" })).toBeNull();
  expect(screen.queryByRole("dialog")).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: /^Commands/ }));
  fireEvent.click(within(screen.getByRole("listbox", { name: "Commands" })).getByRole("option", { name: "Intake" }));
  expect(screen.getByLabelText("Command label")).toHaveValue("Intake");
  expect(screen.getByRole("region", { name: "Where used" })).toHaveTextContent("Not used");
  expect(screen.queryByRole("button", { name: "Path command references" })).toBeNull();
  expect(screen.queryByRole("dialog")).toBeNull();
});

test("stale library deep links show missing entries instead of editing the first entry", () => {
  openCommands("missing");
  render(<App />);
  expect(screen.getByText("Command not found")).toBeInTheDocument();
  act(() => openExtensions("missing"));
  expect(screen.getByText("Extension not found")).toBeInTheDocument();
  act(() => openSensors("missing"));
  expect(screen.getByText("Sensor not found")).toBeInTheDocument();
});

test("a command added by name exports at once, and one whose name gives no code name waits for one", () => {
  openCommands();
  render(<App />);
  fireEvent.click(screen.getByRole("button", { name: "New command" }));
  fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Score" } });
  fireEvent.click(screen.getByRole("button", { name: "Add command" }));
  const validate = (id: string) => validateAuto({ id: "root", kind: "group", type: "sequence", children: [{ id: "run", kind: "command", commandId: id }] }, {
    hostSetlistId: "auto", composerRoute: () => undefined, setlistRoot: () => undefined,
    namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands), language: "java",
  });
  const score = useBindingsStore.getState().bindings.commands[0];
  expect(score.codeRefs).toEqual({ java: "score", python: "score", cpp: "makeScore" });
  expect(validate(score.id)).not.toContainEqual(expect.objectContaining({ code: "invalid_command_ref" }));
  fireEvent.click(screen.getByRole("button", { name: "New command" }));
  fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "2 piece" } });
  fireEvent.click(screen.getByRole("button", { name: "Add command" }));
  const piece = useBindingsStore.getState().bindings.commands.find((command) => command.label === "2 piece")!;
  expect(validate(piece.id)).toContainEqual(expect.objectContaining({ nodeId: "run", code: "invalid_command_ref" }));
  fireEvent.change(screen.getByLabelText("Java code name"), { target: { value: "twoPiece" } });
  expect(validate(piece.id)).not.toContainEqual(expect.objectContaining({ code: "invalid_command_ref" }));
  fireEvent.click(screen.getByRole("button", { name: "New command" }));
  fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Discard this" } });
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(screen.getByLabelText("Command label")).toHaveValue("2 piece");
  expect(useBindingsStore.getState().bindings.commands).toHaveLength(2);
});

