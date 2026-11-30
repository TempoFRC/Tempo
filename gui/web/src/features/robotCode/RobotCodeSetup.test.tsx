import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fakeDesktop, type FakeDesktop } from "../../test/fakeDesktop";
import { PRACTICE_ROBOT, PRACTICE_TEMPLATE } from "../../tutorial/practiceProject";
import { RobotCodeScreen } from "./RobotCodeScreen";
import { RobotCodeSettings } from "./RobotCodeSettings";
import { useCodeScreenStore } from "./codeScreenStore";
import { useCodeActivity } from "./codeActivity";
import { useReadBackStore } from "./readBack";
import { insertProcessor } from "./buildGradle";
import { useProjectFactsStore } from "./projectFacts";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { clearProjectDiscovery } from "../bindings/BindingDiscovery";
import { useMarkOffers, useScanSettings } from "../bindings/foundInCode";
import { useCodeSyncStore } from "../sync/syncStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { DEPOT_RUN } from "../../code/testFixtures";
import type { AutoProject } from "../../workspace/projectStore";
import { CommandsScreen } from "../bindings/CommandsScreen";
import { openCommands } from "../../app/router";
import { insertedDestinations } from "../../test/destinations";

vi.mock("../sync/liveUpdate", async (load) => ({ ...await load<typeof import("../sync/liveUpdate")>(), setLiveUpdate: vi.fn(async () => {}) }));
vi.mock("virtual:tempo-vendordeps", () => ({ default: { version: "1.0.0", pythonVersion: "1.0.0", defaultBundle: "alpha7",
  bundles: [{ id: "alpha7", wpilibVersion: "2027.0.0-alpha-7", fileName: "Tempo-wpilib2027-alpha7.json" }],
  descriptors: { "Tempo.json": '{\n  "fileName": "Tempo.json",\n  "version": "1.0.0"\n}\n' } } }));

const TWO_PIECE: AutoProject = {
  id: "two-piece", name: "Two Piece", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "n-root", type: "sequence", children: [
    { kind: "composer", id: "n-1", composerId: DEPOT_RUN.id },
    { kind: "command", id: "n-2", commandId: "cmd-spin" },
  ] },
};

let desktop: FakeDesktop;
let folder: string;
let project: string;
let code: string;

beforeEach(() => {
  localStorage.clear();
  folder = mkdtempSync(join(tmpdir(), "tempo-code-setup-"));
  for (const file of PRACTICE_TEMPLATE) {
    mkdirSync(dirname(join(folder, file.path)), { recursive: true });
    writeFileSync(join(folder, file.path), file.contents);
  }
  project = join(folder, PRACTICE_ROBOT);
  code = join(project, "src/main/java");
  // the team's own command fields, which the autos can name.
  const container = join(code, "frc/robot/RobotContainer.java");
  writeFileSync(container, readFileSync(container, "utf8").replace("public class RobotContainer {\n",
    "public class RobotContainer {\n  private final Command spinUp = Commands.none();\n  private final Command feed = Commands.none();\n"));
  desktop = fakeDesktop();
  vi.stubGlobal("__TAURI__", { core: { invoke: desktop.invoke } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [TWO_PIECE.id]: structuredClone(TWO_PIECE) } });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: code }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState({ bindings: { ...structuredClone(EMPTY_WORKSPACE_BINDINGS),
    commands: [{ id: "cmd-spin", label: "spinUp", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "spinUp", python: "", cpp: "" } }] },
    migrationError: null, replacementPending: false, recoveryRequired: false });
  usePoseStore.setState({ poses: {} });
  useCodeSyncStore.setState({ live: {}, status: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeActivity.setState({ entries: [] });
  useProjectFactsStore.setState({ facts: null, key: "", reading: false });
  useScanSettings.setState({ autoAdd: false, offerMark: true });
  useMarkOffers.setState({ dismissed: {} });
  useEditorStore.setState({ screen: { view: "code" } });
  clearProjectDiscovery();
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  desktop.dispose();
  rmSync(folder, { recursive: true, force: true });
});

const row = (name: string) => screen.getAllByRole("option").find((entry) => entry.textContent?.includes(name))!;
const chip = (name: string) => row(name)?.querySelector(".rcode-chip")?.textContent;
const read = (path: string) => readFileSync(join(project, path), "utf8");
const gradle = PRACTICE_TEMPLATE.find((file) => file.path.endsWith("/build.gradle"))!.contents;
const manifest = (commands: { name: string; owner: string }[] = []) => {
  mkdirSync(join(project, "build/classes/java/main/META-INF/tempo"), { recursive: true });
  writeFileSync(join(project, "build/classes/java/main/META-INF/tempo/bindings.json"),
    JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands, sensors: [] }));
};

it("adds the vendordep from the copy it carries, then the annotation processor's 2 lines, and takes them out again", async () => {
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(row("build.gradle"));
  const card = () => screen.getByText("Add Tempo's annotation processor?").closest(".rcode-card") as HTMLElement;
  expect(within(card()).getByRole("button", { name: "Add the 2 lines" })).toBeDisabled();
  expect(card()).toHaveTextContent("vendordeps/Tempo.json, which this project doesn't have yet");

  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  const library = screen.getByText("Tempo library installed").closest(".rcode-check") as HTMLElement;
  expect(library).toHaveTextContent("Tempo.json missing");
  await act(async () => fireEvent.click(within(library).getByRole("button", { name: "Add" })));
  expect(read("vendordeps/Tempo.json")).toBe('{\n  "fileName": "Tempo.json",\n  "version": "1.0.0"\n}\n');
  await waitFor(() => expect(screen.getByText("Tempo library installed").closest(".rcode-check")).toHaveTextContent("vendordeps/Tempo.json"));

  fireEvent.click(screen.getByRole("tab", { name: "Code" }));
  await waitFor(() => expect(within(card()).getByRole("button", { name: "Add the 2 lines" })).toBeEnabled());
  await act(async () => fireEvent.click(within(card()).getByRole("button", { name: "Add the 2 lines" })));
  expect(read("build.gradle")).toBe(insertProcessor(gradle, "build.gradle", "Tempo.json").text);
  await waitFor(() => expect(screen.getByText("Annotation processor added")).toBeInTheDocument());
  expect(chip("build.gradle")).toBe("Up to date");

  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Undo" })));
  expect(read("build.gradle")).toBe(gradle);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added vendordeps/Tempo.json")).toBeInTheDocument();
  expect(screen.getByText("Added the annotation processor to build.gradle")).toBeInTheDocument();
  expect(screen.getByText("Removed the annotation processor from build.gradle")).toBeInTheDocument();
});

it("reads the WPILib year from GradleRIO and checks whether the project connects the drivetrain", async () => {
  useSettingsStore.setState({ wpilibYear: "2027" });
  render(<><RobotCodeScreen section="setup" /><RobotCodeSettings /></>);
  // no call in the project yet: the call is offered to copy, and nothing is blocked.
  await screen.findByRole("tab", { name: "Checks" });
  expect(screen.queryByRole("region", { name: "The call that connects the drivetrain" })).toBeNull();
  expect(screen.queryByRole("textbox", { name: "Read pose" })).toBeNull();
  expect(screen.queryByRole("textbox", { name: "Drivetrain class" })).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  expect(screen.getByText("GradleRIO 2026.2.1 in the project")).toBeInTheDocument();
  const check = () => screen.getByText("Drivetrain connected").closest(".rcode-check") as HTMLElement;
  expect(check()).toHaveTextContent("not found");
  expect(check()).toHaveAttribute("data-tone", "accent");
  expect(within(check()).getByRole("button", { name: "Copy the call" })).toBeInTheDocument();
  expect(screen.queryByText("Drivetrain methods found")).toBeNull();

  // a call that builds its own config: found, with what to change.
  const path = join(code, "frc/robot/Drivetrain.java");
  const original = readFileSync(path, "utf8");
  const withCall = (config: string) => original.replace("    // Motors, gyro and pose estimator are created here.\n",
    `    // Motors, gyro and pose estimator are created here.\n    Tempo.configure(RobotState.getInstance()::getEstimatedPose, pose -> m_pose = pose,\n        () -> m_speeds, this::driveRobotRelative, ${config}, this);\n`);
  writeFileSync(path, withCall("new TempoConfig().withMass(54)"));
  const line = withCall("x").split("\n").findIndex((text) => text.includes("Tempo.configure(")) + 1;
  act(() => { window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(check()).toHaveTextContent(`Drivetrain.java, line ${line} · passes a TempoConfig built in the call`));
  expect(check()).toHaveTextContent("Change the fifth argument to TempoSetup.CONFIG.");
  expect(check()).toHaveAttribute("data-tone", "accent");
  expect(within(check()).queryByRole("button")).toBeNull();

  // the call with Tempo's config, with lambdas and another object's getter for the drivetrain: connected.
  writeFileSync(path, withCall("TempoSetup.CONFIG"));
  act(() => { window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(check()).toHaveTextContent(`Drivetrain.java, line ${line}`));
  expect(check()).toHaveAttribute("data-tone", "success");

  const year = screen.getByText("WPILib year").closest(".rcode-check") as HTMLElement;
  fireEvent.click(within(year).getByRole("button", { name: "Use 2026" }));
  expect(useSettingsStore.getState().wpilibYear).toBe("2026");
});

it("offers to mark a command Tempo's autos use once the processor is in, and marks it outside Tempo's block", async () => {
  // the processor is in, but with nothing marked yet it has written no list.
  writeFileSync(join(project, "build.gradle"), insertProcessor(gradle, "build.gradle", "Tempo.json").text);
  render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  fireEvent.click(row("Commands & sensors"));
  const offer = await screen.findByText("Mark spinUp so a rename can't break your autos?");
  const card = offer.closest(".rcode-card") as HTMLElement;
  expect(card).toHaveTextContent("Tempo adds @TempoCommand to the spinUp field in RobotContainer.java.");
  expect(screen.getByRole("button", { name: "Mark it @TempoCommand" })).toBeInTheDocument();
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "Mark spinUp" })));
  const container = readFileSync(join(code, "frc/robot/RobotContainer.java"), "utf8");
  expect(container).toContain("  @TempoCommand private final Command spinUp = Commands.none();");
  // the import goes with the team's own imports, after Tempo's.
  expect(container).toContain("\nimport com.tempo.TempoCommand;\nimport frc.robot.Constants.OperatorConstants;\n");
  await waitFor(() => expect(screen.queryByText("Mark spinUp so a rename can't break your autos?")).toBeNull());
  // Tempo's block is still found where it was, so the file stays up to date.
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  const entry = screen.getByText("Marked spinUp @TempoCommand").closest(".rcode-activity__entry") as HTMLElement;
  // the mark's backup restores from its own Activity entry.
  await act(async () => fireEvent.click(within(entry).getByRole("button", { name: "Restore backup" })));
  await waitFor(() => expect(readFileSync(join(code, "frc/robot/RobotContainer.java"), "utf8")).not.toContain("@TempoCommand private final Command spinUp"));
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  expect(screen.getByText("Tempo's blocks found").closest(".rcode-check")).toHaveTextContent("1 of 1");
});

it("lists a command used in Tempo's autos that Library lacks, adds it, and undoes the add", async () => {
  manifest();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  const path = join(code, "frc/robot/RobotContainer.java");
  const written = readFileSync(path, "utf8");
  const use = written.lastIndexOf("spinUp");
  writeFileSync(path, `${written.slice(0, use)}feed${written.slice(use + "spinUp".length)}`);
  act(() => { clearProjectDiscovery(); window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(chip("Commands & sensors")).toBe("1 new"));
  fireEvent.click(row("Commands & sensors"));
  const card = screen.getByText("1 found that Library doesn't have yet").closest(".rcode-card") as HTMLElement;
  expect(card).toHaveTextContent("feed used in Tempo's autos, not marked yet");
  fireEvent.click(within(card).getByRole("button", { name: "Add to Library" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "feed"]);
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added a command to Library")).toBeInTheDocument();
  expect(screen.getByText("feed (used in Tempo's autos).")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Undo" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp"]);
  expect(useBindingsStore.getState().migrationError).toBeNull();
});

it("lists a command Tempo's autos use in Library's Found section, unmarked, with a link to the auto-add settings", async () => {
  manifest();
  const first = render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  first.unmount();
  const path = join(code, "frc/robot/RobotContainer.java");
  const written = readFileSync(path, "utf8");
  const use = written.lastIndexOf("spinUp");
  writeFileSync(path, `${written.slice(0, use)}feed${written.slice(use + "spinUp".length)}`);
  clearProjectDiscovery();
  openCommands();
  render(<CommandsScreen />);
  const found = await screen.findByRole("region", { name: "Found in robot code" });
  const entry = within(found).getByLabelText("Found command feed");
  expect(entry).toHaveTextContent("feed");
  expect(entry).toHaveTextContent("Used in Tempo's autos, not marked");
  expect(entry).not.toHaveTextContent("@TempoCommand");
  expect(within(found).getByRole("link", { name: "Auto-add settings" })).toBeInTheDocument();
  fireEvent.click(within(entry).getByRole("button", { name: "Add command feed" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "feed"]);
});

it("opens the setup guide by itself once, the first time it shows with no robot project", () => {
  useSettingsStore.setState({ codebaseDir: "" });
  const first = render(<RobotCodeScreen />);
  expect(screen.getByRole("list", { name: "Setup steps" })).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(screen.queryByRole("list", { name: "Setup steps" })).toBeNull();
  first.unmount();
  render(<RobotCodeScreen />);
  expect(screen.queryByRole("list", { name: "Setup steps" })).toBeNull();
});

it("adds what it finds by itself with auto-add on, logging it with Undo", async () => {
  useScanSettings.setState({ autoAdd: true });
  manifest([{ name: "intake", owner: "frc.robot.RobotContainer" }]);
  render(<RobotCodeScreen />);
  await waitFor(() => expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "intake"]));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added a command to Library")).toBeInTheDocument();
  expect(screen.getByText(/Auto-add is on\.$/)).toBeInTheDocument();
  expect(existsSync(join(project, "vendordeps/Tempo.json"))).toBe(false);
});
