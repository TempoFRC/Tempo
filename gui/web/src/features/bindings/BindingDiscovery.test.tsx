import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { openCommands, openExtensions, openSensors } from "../../app/router";
import { setWorkspaceActivity } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingEditorStore } from "./bindingEditorStore";
import { useBindingsStore } from "./bindingsStore";
import { clearProjectDiscovery } from "./BindingDiscovery";
import { CommandsScreen } from "./CommandsScreen";
import { SensorsScreen } from "./SensorsScreen";
import { ExtensionsScreen } from "./ExtensionsScreen";
import { ANNOTATION_SETUP_URL, desktopCodeReader, type Discovery } from "./codeImport";
import * as importer from "./codeImport";

const platform = vi.hoisted(() => ({ desktop: true }));
vi.mock("../../platform/tauriBridge", () => ({ isTauri: () => platform.desktop, invoke: async () => undefined, writeFile: async () => undefined }));

const command = { id: "intake", label: "Intake fuel", driveOwnership: "none" as const, effect: { kind: "none" as const },
  codeRefs: { java: "intakeFuel", python: "intake_fuel", cpp: "IntakeFuel" } };
const manifest = JSON.stringify({ schema: "tempo.bindings/v1", language: "java",
  commands: ["intakeFuel", "ejectFuel"].map((name) => ({ name, owner: "frc.robot.Shooter" })),
  sensors: [{ name: "hasFuel", owner: "frc.robot.Shooter", call: true }],
});

/** makes the Java autos a block in the team file at `path`. */
function autosBlockIn(path: string) {
  const { robotCode, update } = useSettingsStore.getState();
  update({ robotCode: { ...robotCode, java: { ...robotCode.java, homes: { ...robotCode.java.homes, autos: { path, kind: "block" } } } } });
}

beforeEach(() => {
  localStorage.clear();
  clearProjectDiscovery();
  platform.desktop = true;
  setWorkspaceActivity("workspace");
  useBindingsStore.setState({ bindings: { version: 1, commands: [structuredClone(command)], sensors: [] }, hydrated: true,
    migrationError: null, replacementPending: false, recoveryRequired: false });
  useBindingEditorStore.getState().finish();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
  useEditorStore.setState({ pathId: null, waypoints: [] });
  useSettingsStore.setState({ defaultLang: "java", codebaseDir: "/robot/src/main/java" });
  autosBlockIn("frc/robot/Shooter.java");
  vi.spyOn(desktopCodeReader, "list").mockResolvedValue(["src/main/java/frc/robot/Shooter.java"]);
  vi.spyOn(desktopCodeReader, "read").mockImplementation(async (_root, file) => file.endsWith("bindings.json") ? manifest
    : "package frc.robot;\nclass Shooter {\n  @TempoCommand Command intakeFuel;\n  @TempoCommand Command ejectFuel;\n  @TempoSensor boolean hasFuel() { return true; }\n}");
  openCommands("intake");
});

afterEach(() => { vi.restoreAllMocks(); setWorkspaceActivity("workspace"); });

describe("Project detection in the binding tables", () => {
  it("reads on open, shows locations, and adds only the selected found entry", async () => {
    render(<CommandsScreen />);
    const add = await screen.findByRole("button", { name: "Add command ejectFuel" });
    expect(useBindingsStore.getState().bindings.commands).toHaveLength(1);
    // the details name the file and line, with the whole path as the title.
    expect(screen.getByRole("complementary", { name: "Details" })).toHaveTextContent("Shooter.java:3");
    expect(screen.getByTitle("src/main/java/frc/robot/Shooter.java")).toBeInTheDocument();
    expect(screen.getByRole("option", { name: "Intake fuel" })).toHaveTextContent("Shooter.java");
    expect(within(screen.getByRole("region", { name: "Found in robot code" })).getByLabelText("Found command ejectFuel")).toHaveTextContent("@TempoCommand ejectFuel");
    expect(screen.queryByRole("button", { name: "Import from code" })).toBeNull();
    expect(screen.queryByTestId("robot-stub")).toBeNull();
    fireEvent.click(add);
    expect(screen.getByLabelText("Command label")).toHaveValue("ejectFuel");
    expect(screen.queryByRole("button", { name: "Add command ejectFuel" })).toBeNull();
    expect(useBindingsStore.getState().bindings.commands).toHaveLength(2);
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    fireEvent.change(screen.getByLabelText("Command label"), { target: { value: "Eject fuel" } });
    expect(screen.getByRole("option", { name: "Eject fuel" })).toHaveTextContent("ejectFuel");
    fireEvent.click(screen.getByRole("button", { name: "Rescan code" }));
    await waitFor(() => expect(screen.getByRole("button", { name: "Rescan code" })).toBeEnabled());
    expect(screen.queryByRole("button", { name: "Add command ejectFuel" })).toBeNull();
  });

  it("adds a detected sensor method and opens its inspector", async () => {
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(await screen.findByRole("button", { name: "Add sensor hasFuel" }));
    const sensor = useBindingsStore.getState().bindings.sensors[0];
    expect(sensor).toMatchObject({ label: "hasFuel", codeRefs: { java: "hasFuel()" } });
    expect(useEditorStore.getState().screen).toEqual({ view: "sensors", id: sensor.id });
    expect(screen.getByLabelText("Sensor label")).toHaveValue("hasFuel");
    expect(screen.getByLabelText("Java code name")).toHaveValue("hasFuel()");
    await waitFor(() => expect(screen.getByRole("complementary", { name: "Details" })).toHaveTextContent("Shooter.java:5"));
  });

  it("keeps saved entries when the refreshed project no longer marks them", async () => {
    render(<CommandsScreen />);
    await screen.findByRole("button", { name: "Add command ejectFuel" });
    vi.mocked(desktopCodeReader.read).mockResolvedValue(JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands: [], sensors: [] }));
    fireEvent.click(screen.getByRole("button", { name: "Rescan code" }));
    await waitFor(() => expect(screen.getByRole("option", { name: "Intake fuel" })).toHaveTextContent("Not in robot code"));
    expect(useBindingsStore.getState().bindings.commands).toEqual([command]);
  });

  it("shows no discovery controls, locations, or found entries on web", async () => {
    platform.desktop = false;
    useBindingsStore.setState({ bindings: { version: 1, commands: [command, { ...command, id: "empty", label: "Climb", codeRefs: { java: "", python: "", cpp: "" } }], sensors: [] } });
    render(<CommandsScreen />);
    expect(screen.queryByText("In robot code")).toBeNull();
    expect(screen.queryByText("Not in robot code")).toBeNull();
    expect(screen.queryByText("Found in robot code")).toBeNull();
    expect(screen.queryByRole("button", { name: "Rescan code" })).toBeNull();
    expect(screen.queryByRole("button", { name: "Import from code" })).toBeNull();
    expect(screen.queryByRole("button", { name: /^Add all/ })).toBeNull();
    expect(screen.getByRole("option", { name: "Climb" })).toHaveTextContent("No code name");
    expect(screen.getByRole("option", { name: "Intake fuel" })).not.toHaveTextContent("No code name");
    expect(desktopCodeReader.read).not.toHaveBeenCalled();
    expect(desktopCodeReader.list).not.toHaveBeenCalled();
  });

  it("does not read a desktop project during tutorial practice", () => {
    setWorkspaceActivity("practice");
    render(<CommandsScreen />);
    expect(screen.queryByRole("button", { name: "Rescan code" })).toBeNull();
    expect(desktopCodeReader.read).not.toHaveBeenCalled();
  });

  it("retains detections from other files and explains existing import restrictions", async () => {
    autosBlockIn("frc/robot/Autos.java");
    render(<CommandsScreen />);
    expect(await screen.findByRole("button", { name: "Add command ejectFuel" })).toBeDisabled();
    expect(within(screen.getByLabelText("Found command ejectFuel")).getByText(/frc\.robot\.Shooter/)).toBeInTheDocument();
  });

  it("keeps read errors behind a hint without proposing robot code", async () => {
    vi.mocked(desktopCodeReader.read).mockRejectedValue(new Error("Cannot open source file build/classes/java/main/META-INF/tempo/bindings.json: No such file or directory (os error 2)"));
    render(<CommandsScreen />);
    expect(await screen.findByText("Robot project unavailable")).toBeInTheDocument();
    expect(screen.getByRole("note", { name: /annotation processor isn't set up/ })).toHaveAccessibleName(expect.stringContaining("No such file or directory"));
    expect(screen.getByRole("link", { name: "Setup guide" })).toHaveAttribute("href", ANNOTATION_SETUP_URL);
    expect(screen.queryByText(/annotationProcessor/)).toBeNull();
    expect(screen.getByRole("option", { name: "Intake fuel" })).toHaveTextContent("Not checked");
  });

  it.each(["resolve", "reject"] as const)("ignores a stale project's %s after switching folders and languages", async (completion) => {
    let resolve!: (value: Discovery) => void;
    let reject!: (reason: Error) => void;
    const old = new Promise<Discovery>((done, fail) => { resolve = done; reject = fail; });
    vi.spyOn(importer, "discoverFromCode").mockImplementation(async (location) => location.lang === "java" ? old
      : { found: [{ kind: "command", name: "new_command", where: "mechanisms/shooter.py", line: 8 }], unreadable: [] });
    render(<CommandsScreen />);
    act(() => useSettingsStore.setState({ codebaseDir: "/other", defaultLang: "python", codebaseFile: "" }));
    await screen.findByRole("button", { name: "Add command new_command" });
    await act(async () => {
      if (completion === "resolve") resolve({ found: [{ kind: "command", name: "oldCommand", where: "Old.java" }], unreadable: [] });
      else reject(new Error("Old project failed"));
    });
    expect(screen.getByRole("button", { name: "Add command new_command" })).toBeEnabled();
    expect(screen.queryByText("oldCommand")).toBeNull();
    expect(screen.queryByText("Robot project unavailable")).toBeNull();
  });

  it("adds every addable found entry with Add all and leaves blocked ones", async () => {
    const commands = render(<CommandsScreen />);
    await screen.findByRole("group", { name: "Found command ejectFuel" });
    // each tab lists what robot code offers of its own kind.
    expect(screen.queryByRole("group", { name: "Found sensor hasFuel" })).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Add all found commands" }));
    expect(useBindingsStore.getState().bindings.commands.map((entry) => entry.codeRefs.java)).toEqual(["intakeFuel", "ejectFuel"]);
    expect(useBindingsStore.getState().bindings.sensors).toEqual([]);
    expect(screen.queryByRole("button", { name: "Add all found commands" })).toBeNull();
    commands.unmount();
    openSensors();
    render(<SensorsScreen />);
    fireEvent.click(screen.getByRole("button", { name: "Add all found sensors" }));
    expect(useBindingsStore.getState().bindings.sensors.map((entry) => entry.codeRefs.java)).toEqual(["hasFuel()"]);
    expect(screen.queryByRole("group", { name: /^Found / })).toBeNull();
  });

  it("offers Add all only for entries that can be added", async () => {
    autosBlockIn("frc/robot/Autos.java");
    render(<CommandsScreen />);
    expect(await screen.findByRole("button", { name: "Add command ejectFuel" })).toBeDisabled();
    expect(screen.queryByRole("button", { name: "Add all found commands" })).toBeNull();
  });

  it("reads the project once across the Commands, Sensors and Extensions screens until Refresh", async () => {
    const first = render(<CommandsScreen />);
    await screen.findByRole("button", { name: "Add command ejectFuel" });
    const reads = vi.mocked(desktopCodeReader.read).mock.calls.length;
    first.unmount();
    openSensors();
    const second = render(<SensorsScreen />);
    expect(screen.getByRole("button", { name: "Add sensor hasFuel" })).toBeInTheDocument();
    second.unmount();
    openExtensions();
    render(<ExtensionsScreen />);
    expect(screen.queryByRole("region", { name: "Found in robot code" })).toBeNull();
    expect(desktopCodeReader.read).toHaveBeenCalledTimes(reads);
    fireEvent.click(screen.getByRole("button", { name: "Rescan code" }));
    await waitFor(() => expect(screen.getByRole("button", { name: "Rescan code" })).toBeEnabled());
    expect(vi.mocked(desktopCodeReader.read).mock.calls.length).toBeGreaterThan(reads);
  });

  it("reads the project again when the app window regains focus", async () => {
    render(<CommandsScreen />);
    await screen.findByRole("button", { name: "Add command ejectFuel" });
    const reads = vi.mocked(desktopCodeReader.read).mock.calls.length;
    await act(async () => { window.dispatchEvent(new Event("focus")); });
    await waitFor(() => expect(vi.mocked(desktopCodeReader.read).mock.calls.length).toBeGreaterThan(reads));
    expect(await screen.findByRole("button", { name: "Add command ejectFuel" })).toBeInTheDocument();
  });

  it("warns when the robot project has no boolean supplier by a sensor's code name", async () => {
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [
      { id: "aligned", label: "Is aligned", codeRefs: { java: "isAligned", python: "", cpp: "" } },
      { id: "fuel", label: "Has fuel", codeRefs: { java: "hasFuel()", python: "", cpp: "" } },
    ] } });
    openSensors("aligned");
    const view = render(<SensorsScreen />);
    expect(await screen.findByText("No boolean supplier named isAligned was found in the robot project.")).toBeInTheDocument();
    view.unmount();
    openSensors("fuel");
    render(<SensorsScreen />);
    await waitFor(() => expect(screen.getByRole("complementary", { name: "Details" })).toHaveTextContent("Shooter.java:5"));
    expect(screen.queryByText(/No boolean supplier/)).toBeNull();
  });

  it("names the inspector delete button after the entry it deletes", async () => {
    render(<CommandsScreen />);
    const remove = screen.getByRole("button", { name: "Delete Intake fuel" });
    expect(remove).toHaveTextContent("Delete");
    expect(remove.getAttribute("title")).toMatch(/^Delete\. /);
    await screen.findByRole("button", { name: "Add command ejectFuel" });
  });
});
