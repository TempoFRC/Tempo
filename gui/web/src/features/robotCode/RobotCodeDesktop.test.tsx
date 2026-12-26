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
import { checkReadBack, useReadBackStore } from "./readBack";
import { adoptWritten, readTracking, trackingKey } from "./writtenFiles";
import { workspaceRobotFiles } from "./workspaceFiles";
import { defaultDestinations } from "./destinations";
import { useSetupMigration } from "./oldSetup";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { setLiveUpdate, setMasterLive } from "../sync/liveUpdate";
import { insertedDestinations } from "../../test/destinations";
import { trackPlainSource } from "../sync/plainSource";
import { useConstantStore } from "../robot/constantStore";
import { useCodeDrafts } from "./codeDrafts";
import { changeCode, codeValue } from "../../test/codeView";

vi.mock("../sync/liveUpdate", async (load) => ({ ...await load<typeof import("../sync/liveUpdate")>(),
  setLiveUpdate: vi.fn(async () => {}), setMasterLive: vi.fn(async () => {}) }));

let desktop: FakeDesktop;
let folder: string;
let code: string;
/** what the shell's two file dialogs answer, as paths in the code folder; null is a dialog cancelled. */
const dialogs: { newFile: string | null; teamFile: string | null } = { newFile: null, teamFile: null };

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  folder = mkdtempSync(join(tmpdir(), "tempo-code-screen-"));
  for (const file of PRACTICE_TEMPLATE) {
    mkdirSync(dirname(join(folder, file.path)), { recursive: true });
    writeFileSync(join(folder, file.path), file.contents);
  }
  code = join(folder, PRACTICE_ROBOT, "src/main/java");
  desktop = fakeDesktop();
  dialogs.newFile = null; dialogs.teamFile = null;
  vi.stubGlobal("__TAURI__", { core: { invoke: (command: string, args?: Record<string, unknown>) =>
    command === "pick_new_code_file" ? Promise.resolve(dialogs.newFile && { path: dialogs.newFile, existed: existsSync(join(String(args?.codebaseDir), dialogs.newFile)) })
      : command === "pick_codebase_path" ? Promise.resolve(dialogs.teamFile) : desktop.invoke(command, args) } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: {} });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: code }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  usePoseStore.setState({ poses: {} });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeDrafts.setState({ drafts: {} });
  useCodeActivity.setState({ entries: [] });
  useSetupMigration.setState({ unread: null });
  useEditorStore.setState({ screen: { view: "code" } });
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  desktop.dispose();
  rmSync(folder, { recursive: true, force: true });
});

const file = (name: string) => screen.getAllByRole("option").find((row) => row.textContent?.includes(name))!;
const rows = () => screen.getAllByRole("option").map((row) => row.querySelector(".rcode-frow__name")!.textContent);
/** the rows of generated code: the three pieces and the configure call, ahead of the project files Tempo reads. */
const codeRows = () => rows().slice(0, 4);
const chip = (name: string) => file(name).querySelector(".rcode-chip")!.textContent;
const source = (path: string) => readFileSync(join(code, path), "utf8");

it("shows what the first write adds to each file, writes them on their own, then reports them up to date", async () => {
  const drivetrain = source("frc/robot/Drivetrain.java");
  render(<RobotCodeScreen />);
  // the imports and the block are two changes; a new file is one.
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("2 changes"));
  expect(chip("FieldPoses.java")).toBe("1 change");
  expect(chip("TempoSetup.java")).toBe("1 change");
  expect(screen.getByRole("button", { name: "Write 4 changes" })).toBeEnabled();
  const region = screen.getByRole("region", { name: "RobotContainer.java code" }).closest(".source-editor") as HTMLElement;
  // the new block is added under a band; the template's lines around it fold.
  expect(within(region).getByText("Tempo's imports")).toBeInTheDocument();
  expect(within(region).getByText("· with your other imports")).toBeInTheDocument();
  expect(region.querySelectorAll(".source-editor__added-line").length).toBeGreaterThan(0);
  expect(within(region).getAllByRole("button", { name: /unchanged lines? · show/ }).length).toBeGreaterThan(0);
  fireEvent.click(within(region).getAllByRole("button", { name: /unchanged lines? · show/ })[0]);
  expect(within(region).queryByRole("button", { name: /unchanged lines? · show/ })).toBeNull();
  expect(screen.getByText("Changes waiting")).toBeInTheDocument();

  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 4 changes" })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  expect(source("frc/robot/RobotContainer.java")).toMatch(/public final Composer depotRun/);
  expect(source("frc/robot/TempoSetup.java")).toMatch(/public static final TempoConfig CONFIG = new TempoConfig\(\)/);
  // the drive subsystem is the team's file, which no write touches.
  expect(source("frc/robot/Drivetrain.java")).toBe(drivetrain);
  expect(source("frc/robot/FieldPoses.java")).toMatch(/class FieldPoses/);
  expect(screen.getByRole("button", { name: "Write 0 changes" })).toBeDisabled();
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Wrote the autos and paths in RobotContainer.java")).toBeInTheDocument();
  expect(screen.getByText("Wrote FieldPoses.java")).toBeInTheDocument();
});

it("asks before replacing a generated file edited outside Tempo, and restores the backup it keeps", async () => {
  render(<RobotCodeScreen section="waypoints" />);
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("1 change"));
  expect(screen.getByText("Not written yet")).toBeInTheDocument();
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 4 changes" })));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Up to date"));
  const written = source("frc/robot/FieldPoses.java");
  writeFileSync(join(code, "frc/robot/FieldPoses.java"), `${written}// edited\n`);
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Needs you"));
  expect(screen.getByRole("tab", { name: /Code/ })).toHaveTextContent("1");
  const card = screen.getByText("FieldPoses.java changed outside Tempo").closest(".rcode-card")!;
  expect(screen.getByRole("button", { name: /^Write/ })).toHaveTextContent("Write 0 changes");
  await act(async () => fireEvent.click(within(card as HTMLElement).getByRole("button", { name: "Use Tempo's version" })));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Up to date"));
  expect(source("frc/robot/FieldPoses.java")).toBe(written);

  const backups = await screen.findByText(/^1 kept · last today/);
  fireEvent.click(within(backups.closest(".rcode-row") as HTMLElement).getByRole("button", { name: "Restore…" }));
  const dialog = await screen.findByRole("dialog", { name: "Restore FieldPoses.java" });
  await waitFor(() => expect(within(dialog).getByRole("button", { name: "Restore" })).toBeEnabled());
  expect(within(dialog).getByRole("region", { name: "Changes restoring FieldPoses.java" })).toHaveTextContent("// edited");
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Restore" })));
  expect(source("frc/robot/FieldPoses.java")).toBe(`${written}// edited\n`);
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Needs you"));
});

it("refuses a restore when the file changed after the dialog showed it", async () => {
  render(<RobotCodeScreen section="waypoints" />);
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("1 change"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 4 changes" })));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Up to date"));
  writeFileSync(join(code, "frc/robot/FieldPoses.java"), "// first edit\n");
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Needs you"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Use Tempo's version" })));
  const backups = await screen.findByText(/^1 kept · last today/);
  fireEvent.click(within(backups.closest(".rcode-row") as HTMLElement).getByRole("button", { name: "Restore…" }));
  const dialog = await screen.findByRole("dialog", { name: "Restore FieldPoses.java" });
  await waitFor(() => expect(within(dialog).getByRole("button", { name: "Restore" })).toBeEnabled());
  writeFileSync(join(code, "frc/robot/FieldPoses.java"), "// changed meanwhile\n");
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Restore" })));
  expect(within(dialog).getByRole("alert")).toHaveTextContent("changed since it was shown");
  expect(source("frc/robot/FieldPoses.java")).toBe("// changed meanwhile\n");
});

it("offers Restore only on the latest removal, which is the one read-back keeps", async () => {
  render(<RobotCodeScreen />);
  act(() => useReadBackStore.getState().noteRemoved({ file: "RobotContainer.java", paths: [], autos: [structuredClone(DEPOT_SWEEP)] }));
  act(() => useReadBackStore.getState().noteRemoved({ file: "RobotContainer.java", paths: [structuredClone(DEPOT_RUN)], autos: [] }));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getAllByRole("button", { name: "Restore" })).toHaveLength(1);
  expect(screen.getByText("Removed Depot Run").closest(".rcode-activity__entry")).toContainElement(screen.getByRole("button", { name: "Restore" }));
});

it("shows Tempo's block in the file's outline in Place", async () => {
  render(<RobotCodeScreen section="autos" />);
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("2 changes"));
  fireEvent.click(within(screen.getByRole("group", { name: "RobotContainer.java settings" })).getByRole("button", { name: "Place…" }));
  const outline = screen.getByRole("list", { name: "Outline of RobotContainer.java" });
  expect(within(outline).getByText("public class RobotContainer {")).toBeInTheDocument();
  expect(within(outline).getByText("Here now")).toBeInTheDocument();
  expect(within(outline).getByText("Fields at the end of the class")).toBeInTheDocument();
  expect(screen.getByText("Where Tempo's autos goes in RobotContainer.java")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Done" }));
  expect(screen.getByRole("region", { name: "RobotContainer.java code" })).toBeInTheDocument();
});

it("offers Place on every piece that has a file, and says a file Tempo writes whole has nothing to place", async () => {
  render(<RobotCodeScreen section="autos" />);
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("2 changes"));
  expect(screen.getByText("Tempo's code")).toBeInTheDocument();
  const views = () => within(screen.getByRole("group", { name: "View" })).getAllByRole("button").map((button) => button.textContent);
  expect(views()).toEqual(["Changes", "Whole file", "Place"]);
  fireEvent.click(screen.getByRole("button", { name: "Place" }));
  expect(screen.queryByRole("button", { name: "Copy" })).toBeNull();
  fireEvent.click(file("FieldPoses.java"));
  expect(screen.getByText("Tempo owns all of FieldPoses.java")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Back to changes" }));
  expect(useCodeScreenStore.getState().view).toBe("changes");
});

it("shows a read-back conflict on its file, with the document it names", async () => {
  useProjectStore.setState({ autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
  useReadBackStore.setState({ status: { autos: { state: "conflict", file: "RobotContainer.java",
    message: "depotSweep changed in both Tempo and RobotContainer.java. Undo one of the two changes to continue." } } });
  render(<RobotCodeScreen />);
  expect(chip("RobotContainer.java")).toBe("Needs you");
  expect(file("RobotContainer.java")).toHaveAttribute("aria-selected", "true");
  expect(screen.getByText("Changed in this file and in Tempo")).toBeInTheDocument();
  expect(screen.getByText(/Live update skips this file. Other files keep updating./)).toBeInTheDocument();
  // the conflict holds only its own file.
  expect(chip("FieldPoses.java")).not.toBe("Needs you");
  fireEvent.click(screen.getByRole("button", { name: "Open in Autos" }));
  expect(useEditorStore.getState().screen).toMatchObject({ view: "auto", id: DEPOT_SWEEP.id });
});

it("offers to forget what Tempo wrote when read-back cannot take an edit", async () => {
  adoptWritten(trackingKey(code, "java", "frc/robot/RobotContainer.java"), { slices: [{ id: "autos", text: "x();\n", before: "a", after: "b", indent: "", newline: "\n" }] }, "autos");
  useReadBackStore.setState({ status: { autos: { state: "blocked", file: "RobotContainer.java",
    message: "Only path and auto definitions in RobotContainer.java can be edited outside Tempo." } } });
  render(<RobotCodeScreen />);
  expect(screen.getByText("Tempo can't read this file's edit")).toBeInTheDocument();
  expect(screen.getByRole("button", { name: "Forget what Tempo wrote" })).toBeEnabled();
});

it("turns a Live update paused by a destination change back on from its card, and turns every file on from Settings", async () => {
  useCodeSyncStore.setState({ live: { autos: { enabled: false, scope: "", paused: "scope" } } });
  render(<><RobotCodeScreen /><RobotCodeSettings /></>);
  expect(screen.getByText("Live update paused")).toBeInTheDocument();
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Turn Live update on" })));
  expect(setLiveUpdate).toHaveBeenCalledWith("autos", true);
  vi.mocked(setLiveUpdate).mockClear();
  await act(async () => fireEvent.click(within(screen.getByRole("region", { name: "Robot project" })).getByRole("switch", { name: "Live update" })));
  expect(setMasterLive).toHaveBeenCalledWith(true);
});

it("gives each file its own Live update switch, off while the switch for every file is off", async () => {
  useCodeSyncStore.setState({ live: { autos: { enabled: true, scope: "" } } });
  render(<><RobotCodeScreen section="waypoints" /><RobotCodeSettings /></>);
  const every = () => within(screen.getByRole("region", { name: "Robot project" })).getByRole("switch", { name: "Live update" });
  const details = screen.getByRole("group", { name: "FieldPoses.java settings" });
  expect(within(details).getByRole("switch", { name: "Live update" })).not.toBeChecked();
  fireEvent.click(within(details).getByRole("switch", { name: "Live update" }));
  expect(setLiveUpdate).toHaveBeenCalledWith("poses", true);
  expect(every()).toBeChecked();
  fireEvent.click(file("RobotContainer.java"));
  const autos = screen.getByRole("group", { name: "RobotContainer.java settings" });
  expect(within(autos).getByRole("switch", { name: "Live update" })).toBeChecked();
  act(() => useCodeSyncStore.setState({ master: false }));
  expect(await within(autos).findByText("Off for every file")).toBeInTheDocument();
  expect(within(autos).getByRole("switch", { name: "Live update" })).not.toBeChecked();
  // turning a file on brings Live update back for it.
  fireEvent.click(within(autos).getByRole("switch", { name: "Live update" }));
  expect(setLiveUpdate).toHaveBeenCalledWith("autos", true);
  expect(every()).not.toBeChecked();
});

it("logs what read-back removed, with Restore", async () => {
  render(<RobotCodeScreen />);
  act(() => useReadBackStore.getState().noteRemoved({ file: "RobotContainer.java", paths: [], autos: [structuredClone(DEPOT_SWEEP)] }));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Removed Depot Sweep")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Restore" }));
  expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]?.name).toBe("Depot Sweep");
});

it("holds Live update and writes while an open Code view's draft does not parse", () => {
  useEditorStore.getState().setScreen({ view: "path", id: "open" });
  useEditorStore.setState({ pathId: "open", openPathId: "open" });
  useEditorStore.setState({ codeInvalid: true });
  render(<><RobotCodeScreen /><RobotCodeSettings /></>);
  expect(within(screen.getByRole("region", { name: "Robot project" })).getByRole("switch", { name: "Live update" })).toBeDisabled();
  expect(screen.getByRole("button", { name: /^Write/ })).toBeDisabled();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
});

/** writes every file once, through the header's Write. */
async function writeAll() {
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("1 change"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 4 changes" })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
}

it("writes the files with waiting changes on their own and names the one it skipped", async () => {
  render(<RobotCodeScreen />);
  await writeAll();
  writeFileSync(join(code, "frc/robot/FieldPoses.java"), `${source("frc/robot/FieldPoses.java")}// edited\n`);
  act(() => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 }));
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("FieldPoses.java")).toBe("Needs you"));
  await waitFor(() => expect(chip("RobotContainer.java")).toMatch(/changes?$/));
  const write = screen.getByRole("button", { name: /^Write \d+ changes?$/ });
  await act(async () => fireEvent.click(write));
  expect(await screen.findByRole("status")).toHaveTextContent("Wrote RobotContainer.java. Skipped FieldPoses.java, which needs you.");
  expect(source("frc/robot/RobotContainer.java")).toContain("3.9");
  expect(source("frc/robot/FieldPoses.java")).toMatch(/\/\/ edited\n$/);
});

it("shows a file's pending Live update write, with Write now for that file", async () => {
  useCodeSyncStore.setState({ live: { autos: { enabled: true, scope: "" } }, pending: { autos: Date.now() + 1000 } });
  render(<RobotCodeScreen section="autos" />);
  await waitFor(() => expect(screen.getByText("Writing in a moment")).toBeInTheDocument());
  // the pending write belongs to the autos file alone.
  fireEvent.click(file("FieldPoses.java"));
  expect(screen.queryByText("Writing in a moment")).toBeNull();
});

it("Stop writing takes the file away from a piece: the file keeps its code, and the piece goes back to being copied", async () => {
  render(<RobotCodeScreen section="autos" />);
  await writeAll();
  const written = source("frc/robot/RobotContainer.java");
  const key = trackingKey(code, "java", "frc/robot/RobotContainer.java");
  expect(readTracking()[key]?.slices).toBeDefined();
  const details = screen.getByRole("group", { name: "RobotContainer.java settings" });
  expect(within(details).getByText("Written to").closest(".rcode-row")).toHaveTextContent("frc/robot/RobotContainer.java");
  await act(async () => fireEvent.click(within(details).getByRole("button", { name: "Stop" })));
  await waitFor(() => expect(codeRows()).toEqual(["Autos and paths", "FieldPoses.java", "TempoSetup.java", "Configure call"]));
  expect(chip("Autos and paths")).toBe("No file");
  expect(file("Autos and paths")).toHaveAttribute("aria-selected", "true");
  expect(useSettingsStore.getState().robotCode.java.homes.autos).toBeUndefined();
  // nothing of the file is tracked as written; what Tempo left there is kept for adding the autos to it again.
  expect(readTracking()[key]?.slices).toBeUndefined();
  expect(readTracking()[key]?.left?.slices.length).toBeGreaterThan(0);
  const card = screen.getByText("Write this to a file").closest(".rcode-card") as HTMLElement;
  expect(within(card).getByRole("button", { name: "Create a file…" })).toBeEnabled();
  expect(within(card).getByRole("button", { name: "Add to a file…" })).toBeEnabled();
  expect(screen.queryByRole("button", { name: "Start writing again" })).toBeNull();
  expect(screen.queryByRole("group", { name: "View" })).toBeNull();
  // code that is only shown has no settings, so nothing there to stop.
  expect(screen.queryByRole("group", { name: "Autos and paths settings" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Stop" })).toBeNull();
  // a change in Tempo shows in the code to copy and reaches no file.
  act(() => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 }));
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Up to date"));
  expect(screen.getByRole("button", { name: "Write 0 changes" })).toBeDisabled();
  expect(source("frc/robot/RobotContainer.java")).toBe(written);
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Stopped writing RobotContainer.java")).toBeInTheDocument();
});

it("with no files, lists every piece to copy with Create a file and Add to a file", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  render(<RobotCodeScreen />);
  expect(codeRows()).toEqual(["Autos and paths", "Waypoints", "Robot config", "Configure call"]);
  expect(screen.getByRole("button", { name: "Write 0 changes" })).toBeDisabled();
  for (const name of ["Autos and paths", "Waypoints", "Robot config"]) {
    fireEvent.click(file(name));
    expect(chip(name)).toBe("No file");
    const card = screen.getByText("Write this to a file").closest(".rcode-card") as HTMLElement;
    expect(within(card).getByRole("button", { name: "Create a file…" })).toBeEnabled();
    expect(within(card).getByRole("button", { name: "Add to a file…" })).toBeEnabled();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(screen.queryByRole("group", { name: "View" })).toBeNull();
  }
  // the call is copied and never written, so it is offered no file.
  fireEvent.click(file("Configure call"));
  expect(file("Configure call").querySelector(".rcode-chip")).toBeNull();
  expect(document.querySelector(".rcode-card")).toBeNull();
  expect(screen.queryByRole("button", { name: "Create a file…" })).toBeNull();
  expect(screen.getByRole("region", { name: "Configure call code" })).toHaveTextContent(/this::driveRobotRelative,\s*CONFIG,/);
  // nothing was written, and nothing in the project names a file of Tempo's.
  for (const path of ["frc/robot/TempoSetup.java", "frc/robot/TempoPaths.java", "frc/robot/FieldPoses.java"]) expect(existsSync(join(code, path))).toBe(false);
});

it("Create a file writes the piece where the dialog named it and names the row by the file, and Stop writing returns it to copy-only", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  render(<RobotCodeScreen section="setup" />);
  expect(file("Robot config")).toHaveAttribute("aria-selected", "true");
  // a cancelled dialog leaves the piece without a file.
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Create a file…" })));
  expect(rows()).toContain("Robot config");
  expect(desktop.calls.filter((call) => call.cmd === "create_code_file")).toEqual([]);
  dialogs.newFile = "frc/robot/drive/DriveConfig.java";
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Create a file…" })));
  await waitFor(() => expect(codeRows()).toEqual(["Autos and paths", "Waypoints", "DriveConfig.java", "Configure call"]));
  expect(useSettingsStore.getState().robotCode.java.homes).toEqual({ setup: { path: "frc/robot/drive/DriveConfig.java", kind: "file", scope: "frc.robot.drive" } });
  const written = source("frc/robot/drive/DriveConfig.java");
  expect(written).toMatch(/^\/\/ Tempo's GUI writes this file[^\n]*\npackage frc\.robot\.drive;\n/);
  expect(written).toContain("public final class DriveConfig {");
  await waitFor(() => expect(chip("DriveConfig.java")).toBe("Up to date"));
  expect(document.querySelector(".rcode-file__path")).toHaveTextContent("frc/robot/drive/DriveConfig.java");
  expect(screen.getByRole("group", { name: "View" })).toBeInTheDocument();
  // the call names the config by the class its file declares.
  fireEvent.click(file("Configure call"));
  expect(screen.getByRole("region", { name: "Configure call code" })).toHaveTextContent("DriveConfig.CONFIG,");
  fireEvent.click(file("DriveConfig.java"));
  const details = screen.getByRole("group", { name: "DriveConfig.java settings" });
  expect(within(details).getByText("Tempo writes the whole file")).toBeInTheDocument();
  await act(async () => fireEvent.click(within(details).getByRole("button", { name: "Stop" })));
  await waitFor(() => expect(codeRows()).toEqual(["Autos and paths", "Waypoints", "Robot config", "Configure call"]));
  expect(chip("Robot config")).toBe("No file");
  expect(screen.getByRole("button", { name: "Create a file…" })).toBeEnabled();
  expect(useSettingsStore.getState().robotCode.java.homes).toEqual({});
  expect(source("frc/robot/drive/DriveConfig.java")).toBe(written);
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Created DriveConfig.java")).toBeInTheDocument();
  expect(screen.getByText("Stopped writing DriveConfig.java")).toBeInTheDocument();
});

it("Add to a file puts a piece's block at the spot chosen in a team file and names the row by that file", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  const team = source("frc/robot/Drivetrain.java");
  render(<RobotCodeScreen section="setup" />);
  dialogs.teamFile = "frc/robot/Drivetrain.java";
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Add to a file…" })));
  const dialog = await screen.findByRole("dialog", { name: "Add the robot config to Drivetrain.java" });
  expect(within(dialog).getByRole("button", { name: "Add it here" })).toBeDisabled();
  expect(source("frc/robot/Drivetrain.java")).toBe(team);
  fireEvent.click(within(dialog).getByRole("button", { name: "Put it here · End of Drivetrain" }));
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Add it here" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  await waitFor(() => expect(codeRows()).toEqual(["Autos and paths", "Waypoints", "Drivetrain.java", "Configure call"]));
  expect(useSettingsStore.getState().robotCode.java.homes).toEqual({ setup: { path: "frc/robot/Drivetrain.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["Drivetrain"] } } });
  expect(source("frc/robot/Drivetrain.java")).toMatch(/\/\/ tempo:begin config\n[\s\S]*public static final TempoConfig CONFIG = new TempoConfig\(\)[\s\S]*\/\/ tempo:end config\n\}\n$/);
  // everything outside Tempo's two marked blocks is the team's code, as it was.
  expect(source("frc/robot/Drivetrain.java").replace(/[ \t]*\/\/ tempo:begin (config(?:-imports)?)\n[\s\S]*?\/\/ tempo:end \1\n/g, "")).toBe(team);
  expect(within(screen.getByRole("group", { name: "Drivetrain.java settings" })).getByText("One block in your file")).toBeInTheDocument();
  fireEvent.click(file("Configure call"));
  expect(screen.getByRole("region", { name: "Configure call code" })).toHaveTextContent("Drivetrain.CONFIG,");
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added the robot config to Drivetrain.java")).toBeInTheDocument();
});

it("lists the spots a config block can take in Place and moves it to the one chosen", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  const team = source("frc/robot/Drivetrain.java");
  render(<RobotCodeScreen section="setup" />);
  dialogs.teamFile = "frc/robot/Drivetrain.java";
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Add to a file…" })));
  const dialog = await screen.findByRole("dialog", { name: "Add the robot config to Drivetrain.java" });
  fireEvent.click(within(dialog).getByRole("button", { name: "Put it here · End of Drivetrain" }));
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Add it here" })));
  await waitFor(() => expect(chip("Drivetrain.java")).toBe("Up to date"));
  const added = source("frc/robot/Drivetrain.java");
  fireEvent.click(screen.getByRole("button", { name: "Place" }));
  const place = screen.getByRole("region", { name: "Place Tempo's code" });
  expect(within(place).getByText("Where Tempo's robot config goes in Drivetrain.java")).toBeInTheDocument();
  const outline = await within(place).findByRole("list", { name: "Outline of Drivetrain.java" });
  // the block shows at the spot it is in, and every other spot of the class is offered.
  expect(within(outline).getByText("Here now").closest(".rcode-outline__block")).toHaveTextContent("End of Drivetrain");
  expect(within(outline).queryByRole("button", { name: "Put it here · End of Drivetrain" })).toBeNull();
  expect(within(place).queryByText(/cut the block/)).toBeNull();
  fireEvent.click(within(outline).getByRole("button", { name: "Put it here · Top of Drivetrain" }));
  expect(within(outline).getByText("Moves here").closest(".rcode-outline__block")).toHaveTextContent("Top of Drivetrain");
  expect(within(outline).getByRole("button", { name: "Put it here · End of Drivetrain · where it is now" })).toBeInTheDocument();
  expect(within(place).getByText("Moving it rewrites Drivetrain.java once. A backup is kept.")).toBeInTheDocument();
  expect(source("frc/robot/Drivetrain.java")).toBe(added);
  await act(async () => fireEvent.click(within(place).getByRole("button", { name: "Done" })));
  await waitFor(() => expect(source("frc/robot/Drivetrain.java")).not.toBe(added));
  const moved = source("frc/robot/Drivetrain.java");
  expect(moved).toMatch(/class Drivetrain[^\n]*\{\n\s*\/\/ tempo:begin config\n/);
  expect(moved.match(/tempo:begin config\n/g)).toHaveLength(1);
  const withoutBlocks = (text: string) => text.replace(/[ \t]*\/\/ tempo:begin (config(?:-imports)?)\n[\s\S]*?\/\/ tempo:end \1\n/g, "");
  expect(withoutBlocks(moved)).toBe(team);
  expect(screen.getByRole("region", { name: "Drivetrain.java code" })).toBeInTheDocument();
  await waitFor(() => expect(chip("Drivetrain.java")).toBe("Up to date"));
  // Place now shows the block at the spot it moved to.
  fireEvent.click(screen.getByRole("button", { name: "Place" }));
  await waitFor(() => expect(screen.getByText("Here now").closest(".rcode-outline__block")).toHaveTextContent("Top of Drivetrain"));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Moved the robot config in Drivetrain.java")).toBeInTheDocument();
});

it("Add to a file takes a CONFIG the file already declares as Tempo's block, and refuses one it can't put its markers around", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  const team = source("frc/robot/Drivetrain.java");
  const closing = team.lastIndexOf("}");
  const withMember = (member: string) => `${team.slice(0, closing)}${member}${team.slice(closing)}`;
  render(<RobotCodeScreen section="setup" />);
  dialogs.teamFile = "frc/robot/Drivetrain.java";
  const openDialog = async () => {
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Add to a file…" })));
    return screen.findByRole("dialog", { name: "Add the robot config to Drivetrain.java" });
  };

  // a CONFIG that shares its line with another member: the name is listed and nothing can be added.
  writeFileSync(join(code, "frc/robot/Drivetrain.java"), withMember("    static final TempoConfig CONFIG = null; int other;\n"));
  let dialog = await openDialog();
  expect(within(dialog).getByText("Drivetrain.java already defines CONFIG. Remove or rename it there, then add the robot config again.")).toBeInTheDocument();
  expect(within(dialog).getByRole("button", { name: "Add it here" })).toBeDisabled();
  expect(within(dialog).queryByRole("list")).toBeNull();
  fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());

  // Tempo's own CONFIG on lines of its own: Tempo marks it as its block and leaves its text alone.
  const tempos = workspaceRobotFiles().pieces.find((piece) => piece.id === "setup")!.text;
  const member = `${tempos.slice(tempos.indexOf("public static final TempoConfig CONFIG")).split("\n").map((line) => line ? `    ${line}` : line).join("\n")}\n`;
  const own = withMember(member);
  writeFileSync(join(code, "frc/robot/Drivetrain.java"), own);
  dialog = await openDialog();
  expect(await within(dialog).findByText("Drivetrain.java already defines CONFIG the way Tempo writes it. Tempo adds its marker comments around that code and keeps a backup.")).toBeInTheDocument();
  expect(within(dialog).queryByRole("list")).toBeNull();
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Use that code" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  const wrapped = source("frc/robot/Drivetrain.java");
  expect(wrapped.split("\n").filter((line) => !/tempo:(?:begin|end) config$/.test(line)).join("\n")).toBe(own);
  expect(wrapped).toMatch(/\/\/ tempo:begin config\n    public static final TempoConfig CONFIG = new TempoConfig\(\)\n/);
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toMatchObject({ path: "frc/robot/Drivetrain.java", kind: "block" });
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added Tempo's marker comments around the code there. A backup was kept.")).toBeInTheDocument();
});

it("Add to a file asks which version stays when the file's config differs from Tempo's, and does what is chosen", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  const team = source("frc/robot/Drivetrain.java");
  const closing = team.lastIndexOf("}");
  const withMember = (member: string) => `${team.slice(0, closing)}${member}${team.slice(closing)}`;
  const tempos = workspaceRobotFiles().pieces.find((piece) => piece.id === "setup")!.text;
  const member = `${tempos.slice(tempos.indexOf("public static final TempoConfig CONFIG")).split("\n").map((line) => line ? `    ${line}` : line).join("\n")}\n`;
  render(<RobotCodeScreen section="setup" />);
  dialogs.teamFile = "frc/robot/Drivetrain.java";
  const openDialog = async () => {
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Add to a file…" })));
    return screen.findByRole("dialog", { name: "Add the robot config to Drivetrain.java" });
  };
  const writes = () => desktop.calls.filter((call) => call.cmd === "write_code_file").length;
  // an import saves the workspace's robot config, which the stand-in shell keeps nowhere.
  const shell = (globalThis as unknown as { __TAURI__: { core: { invoke: (command: string, args?: Record<string, unknown>) => Promise<unknown> } } }).__TAURI__.core.invoke;
  vi.stubGlobal("__TAURI__", { core: { invoke: (command: string, args?: Record<string, unknown>) => command === "write_file" ? Promise.resolve() : shell(command, args) } });

  // a CONFIG Tempo can't read: the file's version can't be kept, and the dialog says why.
  const unread = withMember("    static final TempoConfig CONFIG =\n        null;\n");
  writeFileSync(join(code, "frc/robot/Drivetrain.java"), unread);
  let dialog = await openDialog();
  expect(await within(dialog).findByText("Drivetrain.java already has the robot config, and it differs from Tempo's.")).toBeInTheDocument();
  expect(within(dialog).getByText("The robot config differs.")).toBeInTheDocument();
  expect(within(dialog).getByText(/^Tempo can't import the file's version\. /)).toBeInTheDocument();
  expect(within(dialog).getByRole("button", { name: "Keep the file's version" })).toBeDisabled();
  expect(within(dialog).getByRole("button", { name: "Write Tempo's version" })).toBeEnabled();
  expect(within(dialog).queryByRole("button", { name: /^Use that/ })).toBeNull();
  expect(writes()).toBe(0);
  fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  expect(source("frc/robot/Drivetrain.java")).toBe(unread);

  // a CONFIG with another mass: the setting is listed with both values, and nothing changes until a version is chosen.
  const lighter = withMember(member.replace(".withMass(54)", ".withMass(51)"));
  expect(lighter).not.toBe(withMember(member));
  writeFileSync(join(code, "frc/robot/Drivetrain.java"), lighter);
  dialog = await openDialog();
  expect(await within(dialog).findByText("Robot mass: 54 kg in Tempo, 51 kg in Drivetrain.java")).toBeInTheDocument();
  expect(within(dialog).getByText(/^Keeping the file's version imports it into Tempo\. Writing Tempo's version replaces that code and keeps a backup\.\s+Tempo adds its marker comments around the code either way\.$/)).toBeInTheDocument();
  expect(source("frc/robot/Drivetrain.java")).toBe(lighter);
  expect(useRobotStore.getState().config.mass).toBe("54 kg");
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toBeUndefined();
  // the file's version: Robot takes the mass, and the code stays as it is between Tempo's markers.
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Keep the file's version" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  expect(useRobotStore.getState().config.mass).toBe("51 kg");
  expect(source("frc/robot/Drivetrain.java").split("\n").filter((line) => !/tempo:(?:begin|end) config$/.test(line)).join("\n")).toBe(lighter);

  // Tempo's version: the block in the file takes Tempo's mass, and Robot keeps it.
  await act(async () => fireEvent.click(within(screen.getByRole("group", { name: "Drivetrain.java settings" })).getByRole("button", { name: "Stop" })));
  await waitFor(() => expect(useSettingsStore.getState().robotCode.java.homes.setup).toBeUndefined());
  act(() => useRobotStore.setState({ config: { ...useRobotStore.getState().config, mass: "60 kg" } }));
  dialog = await openDialog();
  expect(await within(dialog).findByText("Robot mass: 60 kg in Tempo, 51 kg in Drivetrain.java")).toBeInTheDocument();
  const before = writes();
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Write Tempo's version" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  expect(writes()).toBe(before + 1);
  expect(source("frc/robot/Drivetrain.java")).toContain(".withMass(60)");
  expect(source("frc/robot/Drivetrain.java")).not.toContain(".withMass(51)");
  expect(useRobotStore.getState().config.mass).toBe("60 kg");
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Tempo's version replaced the code there. A backup was kept.")).toBeInTheDocument();
});

it("Add to a file takes over autos Tempo left in the file, asks which version stays of edited ones, and refuses a clash it can't track", async () => {
  render(<RobotCodeScreen section="autos" />);
  await writeAll();
  const left = source("frc/robot/RobotContainer.java");
  await act(async () => fireEvent.click(within(screen.getByRole("group", { name: "RobotContainer.java settings" })).getByRole("button", { name: "Stop" })));
  await waitFor(() => expect(chip("Autos and paths")).toBe("No file"));
  dialogs.teamFile = "frc/robot/RobotContainer.java";
  const openDialog = async () => {
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Add to a file…" })));
    return screen.findByRole("dialog", { name: "Add the autos and paths to RobotContainer.java" });
  };
  const cancel = async (dialog: HTMLElement) => {
    fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
    await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  };

  // a path under one of Tempo's names, in code Tempo can't take as one block: the name is listed and nothing can be added.
  writeFileSync(join(code, "frc/robot/RobotContainer.java"), left.replace(".resetOdometry(true)", ".resetOdometry(false)").replace(/(public RobotContainer\(\) \{\n)/,
    "$1    Composer backUp = Composer.startAt(new Pose2d(0, 0, new Rotation2d(0))).to(1, 1, new Rotation2d(0));\n"));
  expect(source("frc/robot/RobotContainer.java")).not.toBe(left);
  let dialog = await openDialog();
  expect(within(dialog).getByText("RobotContainer.java already defines depotRun. Remove or rename it there, then add the autos again.")).toBeInTheDocument();
  expect(within(dialog).getByRole("button", { name: "Add it here" })).toBeDisabled();
  expect(within(dialog).queryByRole("list")).toBeNull();
  await cancel(dialog);

  // the autos Tempo left, edited since: the dialog names the path that differs and asks which version stays.
  writeFileSync(join(code, "frc/robot/RobotContainer.java"), left.replace(".resetOdometry(true)", ".resetOdometry(false)"));
  dialog = await openDialog();
  expect(await within(dialog).findByText("RobotContainer.java already has the autos and paths, and they differ from Tempo's.")).toBeInTheDocument();
  expect(within(dialog).getByText("Different: depotRun")).toBeInTheDocument();
  expect(within(dialog).getByRole("button", { name: "Keep the file's version" })).toBeEnabled();
  expect(within(dialog).getByRole("button", { name: "Write Tempo's version" })).toBeEnabled();
  expect(within(dialog).queryByRole("button", { name: "Use those autos" })).toBeNull();
  await cancel(dialog);

  // as Tempo left them: taken over where they are, with no spot to choose and nothing written.
  writeFileSync(join(code, "frc/robot/RobotContainer.java"), left);
  dialog = await openDialog();
  expect(await within(dialog).findByText("RobotContainer.java still has the autos Tempo wrote. Tempo keeps writing them there.")).toBeInTheDocument();
  expect(within(dialog).queryByRole("list")).toBeNull();
  const writes = desktop.calls.filter((call) => call.cmd === "write_code_file").length;
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Use those autos" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  expect(desktop.calls.filter((call) => call.cmd === "write_code_file")).toHaveLength(writes);
  expect(source("frc/robot/RobotContainer.java")).toBe(left);
  expect(useSettingsStore.getState().robotCode.java.homes.autos).toEqual({ path: "frc/robot/RobotContainer.java", kind: "block", className: "RobotContainer" });
  // the next change is written into the block that was taken over.
  act(() => useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 }));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("1 change"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 1 change" })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  expect(source("frc/robot/RobotContainer.java").match(/Composer depotRun\b/g)).toHaveLength(1);
  expect(source("frc/robot/RobotContainer.java")).toContain("3.9");
});

it("puts Read edits back on the setup file only", async () => {
  render(<RobotCodeScreen section="setup" />);
  const details = screen.getByRole("group", { name: "TempoSetup.java settings" });
  const toggle = within(details).getByRole("switch", { name: "Read edits back" });
  expect(toggle).toBeChecked();
  fireEvent.click(toggle);
  expect(useCodeSyncStore.getState().live.setup?.readBack).toBe(false);
  expect(within(details).getByText("The next write replaces edits and keeps a backup")).toBeInTheDocument();
  fireEvent.click(file("RobotContainer.java"));
  expect(within(screen.getByRole("group", { name: "RobotContainer.java settings" })).queryByRole("switch", { name: "Read edits back" })).toBeNull();
});

it("lists every kept backup and restores the one chosen", async () => {
  render(<RobotCodeScreen section="waypoints" />);
  await writeAll();
  const first = source("frc/robot/FieldPoses.java");
  for (const mark of ["// one", "// two", "// three"]) {
    writeFileSync(join(code, "frc/robot/FieldPoses.java"), `${first}${mark}\n`);
    act(() => window.dispatchEvent(new Event("focus")));
    await waitFor(() => expect(chip("FieldPoses.java")).toBe("Needs you"));
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Use Tempo's version" })));
    await waitFor(() => expect(chip("FieldPoses.java")).toBe("Up to date"));
  }
  const backups = await screen.findByText(/^3 kept · last today/);
  fireEvent.click(within(backups.closest(".rcode-row") as HTMLElement).getByRole("button", { name: "Restore…" }));
  const dialog = await screen.findByRole("dialog", { name: "Restore FieldPoses.java" });
  const choices = within(dialog).getAllByRole("radio");
  expect(choices).toHaveLength(3);
  expect(choices[0]).toHaveAttribute("aria-checked", "true");
  await waitFor(() => expect(within(dialog).getByRole("region", { name: "Changes restoring FieldPoses.java" })).toHaveTextContent("// three"));
  fireEvent.click(choices[2]);
  await waitFor(() => expect(within(dialog).getByRole("region", { name: "Changes restoring FieldPoses.java" })).toHaveTextContent("// one"));
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Restore" })));
  expect(source("frc/robot/FieldPoses.java")).toBe(`${first}// one\n`);
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Restored FieldPoses.java")).toBeInTheDocument();
  // every write's entry keeps its own backup.
  expect(screen.getAllByRole("button", { name: "Restore backup" }).length).toBeGreaterThan(1);
});

it("turns New code tracking on and off in Settings > Robot code", async () => {
  render(<RobotCodeSettings />);
  const toggle = screen.getByRole("switch", { name: "New code tracking" });
  expect(toggle).not.toBeChecked();
  expect(screen.getByText("Kept on this computer")).toBeInTheDocument();
  fireEvent.click(toggle);
  expect(useSettingsStore.getState().newCodeTracking).toBe(true);
  expect(screen.getByText("Kept with the workspace")).toBeInTheDocument();
});

it("walks the setup guide's drivetrain step: the call to copy and a check that never blocks Next", async () => {
  const path = join(code, "frc/robot/Drivetrain.java");
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
  expect([...document.querySelectorAll(".rcode-guide__pill")].map((pill) => pill.textContent!.replace(/^[\d✓]+/, ""))).toEqual(["Project", "Files", "Drivetrain", "Field & sensors", "Review"]);
  for (const step of ["Next: Files", "Next: Drivetrain"]) fireEvent.click(screen.getByRole("button", { name: step }));
  expect(screen.getByRole("heading", { name: "Connect the drivetrain" })).toBeInTheDocument();
  expect(screen.getByText("Add this once to your robot code")).toBeInTheDocument();
  expect(document.querySelector(".rcode-guide__blurb")).toBeNull();
  const call = screen.getByRole("region", { name: "The call that connects the drivetrain" });
  expect(call).toHaveTextContent("Tempo.configure(");
  expect(call).toHaveTextContent("TempoSetup.CONFIG,");
  for (const name of ["Drivetrain class", "Read pose", "Reset pose", "Read robot-relative speeds", "Drive robot-relative"]) {
    expect(screen.queryByRole("textbox", { name })).toBeNull();
    expect(screen.queryByRole("combobox", { name })).toBeNull();
  }
  expect(screen.queryByText("Where should the robot setup go?")).toBeNull();
  expect(await screen.findByText("Not found")).toBeInTheDocument();
  expect(screen.getByRole("button", { name: "Next: Field & sensors" })).toBeEnabled();

  const original = source("frc/robot/Drivetrain.java");
  const withCall = (config: string) => original.replace("    // Motors, gyro and pose estimator are created here.\n",
    `    // Motors, gyro and pose estimator are created here.\n    Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds, this::driveRobotRelative, ${config}, this);\n`);
  writeFileSync(path, withCall("Constants.TEMPO"));
  act(() => window.dispatchEvent(new Event("focus")));
  expect(await screen.findByText(/^Drivetrain\.java, line \d+ · passes Constants\.TEMPO\. Change the fifth argument to TempoSetup\.CONFIG\.$/)).toBeInTheDocument();
  expect(screen.getByRole("button", { name: "Next: Field & sensors" })).toBeEnabled();
  writeFileSync(path, withCall("TempoSetup.CONFIG"));
  act(() => window.dispatchEvent(new Event("focus")));
  const found = await screen.findByText(/^✓ Drivetrain\.java, line \d+$/);
  expect(found).toHaveAttribute("data-tone", "success");
  // Review lists the setup file as a whole file, and the team's drivetrain file is not among what Tempo touches.
  for (const step of ["Next: Field & sensors", "Next: Review"]) fireEvent.click(screen.getByRole("button", { name: step }));
  const touched = [...document.querySelectorAll(".rcode-guide__map-file .rcode-mono")].map((entry) => entry.textContent);
  expect(touched).toContain("TempoSetup.java");
  expect(touched).not.toContain("Drivetrain.java");
});

it("asks about a setup file edit it cannot read, and Keep my code takes the file away from the config", async () => {
  render(<RobotCodeScreen section="setup" />);
  await writeAll();
  const written = source("frc/robot/TempoSetup.java");
  const edited = written.replace(/\.withMass\([\d.]+\)/, ".withMass(new TempoConfig().mass())");
  writeFileSync(join(code, "frc/robot/TempoSetup.java"), edited);
  await act(async () => { await checkReadBack(["config"]); });
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Needs you"));
  const card = (await screen.findByText("TempoSetup.java changed outside Tempo")).closest(".rcode-card") as HTMLElement;
  await waitFor(() => expect(card).toHaveTextContent(/exactly one TempoConfig chain/));
  expect(card).toHaveTextContent("Tempo doesn't write this file.");
  expect(within(card).getByRole("button", { name: "Use Tempo's version" })).toBeInTheDocument();
  expect(screen.getByRole("button", { name: /^Write/ })).toHaveTextContent("Write 0 changes");
  expect(source("frc/robot/TempoSetup.java")).toBe(edited);
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "Keep my code" })));
  await waitFor(() => expect(chip("Robot config")).toBe("No file"));
  expect(rows()).not.toContain("TempoSetup.java");
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toBeUndefined();
  expect(readTracking()[trackingKey(code, "java", "frc/robot/TempoSetup.java")]).toBeUndefined();
  act(() => useRobotStore.getState().setRobot({ mass: "70 kg" }));
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(screen.getByRole("region", { name: "Robot config code" })).toHaveTextContent(".withMass(70)"));
  expect(chip("Robot config")).toBe("No file");
  expect(source("frc/robot/TempoSetup.java")).toBe(edited);
});

it("replaces an unreadable setup file edit with Tempo's version only on request, keeping a backup", async () => {
  render(<RobotCodeScreen section="setup" />);
  await writeAll();
  const written = source("frc/robot/TempoSetup.java");
  const edited = written.replace(/\.withMass\([\d.]+\)/, ".withMass(new TempoConfig().mass())");
  writeFileSync(join(code, "frc/robot/TempoSetup.java"), edited);
  act(() => window.dispatchEvent(new Event("focus")));
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Needs you"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Use Tempo's version" })));
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Up to date"));
  expect(source("frc/robot/TempoSetup.java")).toBe(written);
  const backups = await screen.findByText(/^1 kept · last today/);
  fireEvent.click(within(backups.closest(".rcode-row") as HTMLElement).getByRole("button", { name: "Restore…" }));
  const dialog = await screen.findByRole("dialog", { name: "Restore TempoSetup.java" });
  await waitFor(() => expect(within(dialog).getByRole("button", { name: "Restore" })).toBeEnabled());
  // restoring the backup puts the hand edit back.
  await act(async () => fireEvent.click(within(dialog).getByRole("button", { name: "Restore" })));
  expect(source("frc/robot/TempoSetup.java")).toBe(edited);
});

it("offers the one migration of an old setup block, and runs it only after it is confirmed", async () => {
  const path = join(code, "frc/robot/Drivetrain.java");
  const block = "    Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds, this::driveRobotRelative, TempoConfig.of(swerve), this);\n";
  const old = source("frc/robot/Drivetrain.java").replace("    // Motors, gyro and pose estimator are created here.\n", `    // Motors, gyro and pose estimator are created here.\n${block}`);
  writeFileSync(path, old);
  const start = old.indexOf(block);
  adoptWritten(trackingKey(code, "java", "frc/robot/Drivetrain.java"), { slices: trackPlainSource(old, "java", [
    { id: "config-imports", start: 0, end: 0, indent: "", newline: "\n" }, { id: "config", start, end: start + block.length, indent: "    ", newline: "\n" }]).slices }, "setup");
  render(<RobotCodeScreen section="setup" />);
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Needs you"));
  const card = screen.getByText("Drivetrain.java still has Tempo's old setup block").closest(".rcode-card") as HTMLElement;
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  expect(screen.getByText("Old setup block").closest(".rcode-check")).toHaveTextContent("in Drivetrain.java");
  fireEvent.click(within(card).getByRole("button", { name: "Split the block…" }));
  const dialog = screen.getByRole("dialog", { name: "Split the old setup block?" });
  expect(dialog).toHaveTextContent("A backup of each file is kept.");
  // the config stays in the class the old block is in; the dialog has nothing to choose.
  expect(dialog).toHaveTextContent("The config becomes one marked block in Drivetrain.java, and Tempo keeps writing it.");
  expect(within(dialog).queryAllByRole("radio")).toEqual([]);
  // nothing is written before the confirmation, and Cancel leaves everything as it was.
  expect(source("frc/robot/Drivetrain.java")).toBe(old);
  fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
  expect(source("frc/robot/Drivetrain.java")).toBe(old);
  fireEvent.click(within(card).getByRole("button", { name: "Split the block…" }));
  await act(async () => fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Split it" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  expect(source("frc/robot/Drivetrain.java")).toContain("    Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds, this::driveRobotRelative, Drivetrain.CONFIG, this);\n");
  expect(source("frc/robot/Drivetrain.java")).toMatch(/\/\/ tempo:begin config\n[\s\S]*public static final TempoConfig CONFIG = new TempoConfig\(\)[\s\S]*\/\/ tempo:end config\n\}\n$/);
  expect(existsSync(join(code, "frc/robot/TempoSetup.java"))).toBe(false);
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: "frc/robot/Drivetrain.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["Drivetrain"] } });
  await waitFor(() => expect(screen.queryByText("Old setup block")).toBeNull());
  await waitFor(() => expect(screen.getByText("Drivetrain connected").closest(".rcode-check")).toHaveAttribute("data-tone", "success"));
  fireEvent.click(screen.getByRole("tab", { name: "Code" }));
  expect(rows()).toContain("Drivetrain.java");
  expect(rows()).not.toContain("TempoSetup.java");
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Kept the robot config in Drivetrain.java, as its own block")).toBeInTheDocument();
});

it("stops a migration at an old setup block it cannot read, changes nothing, and finishes once the call is pasted by hand", async () => {
  const path = join(code, "frc/robot/Drivetrain.java");
  const block = "    Tempo.configure(this::getPose, this::resetPose, this::getRobotRelativeSpeeds, this::driveRobotRelative, TempoConfig.of(swerve), this);\n";
  const old = source("frc/robot/Drivetrain.java").replace("    // Motors, gyro and pose estimator are created here.\n", `    // Motors, gyro and pose estimator are created here.\n${block}`);
  const start = old.indexOf(block);
  adoptWritten(trackingKey(code, "java", "frc/robot/Drivetrain.java"), { slices: trackPlainSource(old, "java", [
    { id: "config-imports", start: 0, end: 0, indent: "", newline: "\n" }, { id: "config", start, end: start + block.length, indent: "    ", newline: "\n" }]).slices }, "setup");
  // the call was edited by hand since Tempo wrote it.
  const edited = old.replace("TempoConfig.of(swerve), this);", "TempoConfig.of(swerve), this /* drive */);");
  writeFileSync(path, edited);
  const line = edited.slice(0, edited.indexOf("    Tempo.configure(")).split("\n").length;
  render(<RobotCodeScreen section="setup" />);
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("Needs you"));
  fireEvent.click(within(screen.getByText("Drivetrain.java still has Tempo's old setup block").closest(".rcode-card") as HTMLElement).getByRole("button", { name: "Split the block…" }));
  await act(async () => fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Split it" })));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  const card = (await screen.findByText("Tempo can't read its old setup block in Drivetrain.java")).closest(".rcode-card") as HTMLElement;
  expect(card).toHaveTextContent(`Line ${line}: Tempo.configure(`);
  expect(card).toHaveTextContent("Nothing was changed. Paste the new call over the old block in Drivetrain.java by hand, then confirm.");
  expect(source("frc/robot/Drivetrain.java")).toBe(edited);
  expect(existsSync(join(code, "frc/robot/TempoSetup.java"))).toBe(false);
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual(insertedDestinations().java.homes.setup);
  expect(readTracking()[trackingKey(code, "java", "frc/robot/Drivetrain.java")]?.slices).toBeDefined();
  // confirming with the old call still there is refused, and says why.
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "I pasted the call" })));
  await waitFor(() => expect(screen.getAllByText(/this call does not pass Drivetrain\.CONFIG as its config/)).toHaveLength(2));
  expect(source("frc/robot/Drivetrain.java")).toBe(edited);
  const pasted = edited.replace("TempoConfig.of(swerve), this /* drive */);", "Drivetrain.CONFIG, this);");
  writeFileSync(path, pasted);
  await act(async () => fireEvent.click(within(screen.getByText("Tempo can't read its old setup block in Drivetrain.java").closest(".rcode-card") as HTMLElement)
    .getByRole("button", { name: "I pasted the call" })));
  await waitFor(() => expect(source("frc/robot/Drivetrain.java")).toMatch(/\/\/ tempo:begin config\n[\s\S]*public static final TempoConfig CONFIG = new TempoConfig\(\)/));
  expect(source("frc/robot/Drivetrain.java")).toContain("Drivetrain.CONFIG, this);");
  await waitFor(() => expect(screen.queryByText("Tempo can't read its old setup block in Drivetrain.java")).toBeNull());
  expect(readTracking()[trackingKey(code, "java", "frc/robot/Drivetrain.java")]?.slices).toBeUndefined();
  expect(useSettingsStore.getState().robotCode.java.homes.setup).toEqual({ path: "frc/robot/Drivetrain.java", kind: "block", holder: { scope: ["frc", "robot"], classes: ["Drivetrain"] } });
});

it("gives each piece its file in the setup guide's Files step, and lists in Review only the pieces that have one", async () => {
  useSettingsStore.getState().update({ robotCode: defaultDestinations() });
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
  fireEvent.click(screen.getByRole("button", { name: "Next: Files" }));
  expect(screen.getByRole("heading", { name: "Files for Tempo's code" })).toBeInTheDocument();
  const pieces = () => [...document.querySelectorAll(".rcode-guide__rows .rcode-guide__row")].slice(0, 3) as HTMLElement[];
  expect(pieces().map((entry) => entry.querySelector(".rcode-row__label")!.textContent)).toEqual([
    "Robot configNo file", "Autos and pathsNo file", "WaypointsNo file"]);
  for (const entry of pieces()) {
    expect(within(entry).getByRole("button", { name: "Create a file…" })).toBeEnabled();
    expect(within(entry).getByRole("button", { name: "Add to a file…" })).toBeEnabled();
  }
  // nothing names a file or asks for a package or a class name.
  expect(document.querySelector(".rcode-guide__rows")!.textContent).not.toMatch(/\.java|TempoSetup|TempoPaths|FieldPoses|RobotContainer/);
  expect(document.querySelectorAll(".rcode-guide__rows input, .rcode-guide__rows select").length).toBe(0);
  dialogs.newFile = "frc/robot/AutoPoses.java";
  await act(async () => fireEvent.click(within(pieces()[2]).getByRole("button", { name: "Create a file…" })));
  await waitFor(() => expect(pieces()[2].querySelector(".rcode-row__label")).toHaveTextContent("Waypointsfrc/robot/AutoPoses.java · whole file"));
  expect(source("frc/robot/AutoPoses.java")).toContain("public final class AutoPoses {");
  expect(within(pieces()[2]).getByRole("button", { name: "Stop writing" })).toBeEnabled();
  for (const step of ["Next: Drivetrain", "Next: Field & sensors", "Next: Review"]) fireEvent.click(screen.getByRole("button", { name: step }));
  await waitFor(() => expect([...document.querySelectorAll(".rcode-guide__map-file")].map((entry) => entry.textContent)).toEqual(["AutoPoses.javawhole file"]));
  fireEvent.click(screen.getByRole("button", { name: "Back" }));
  fireEvent.click(screen.getByRole("button", { name: "Back" }));
  fireEvent.click(screen.getByRole("button", { name: "Back" }));
  await act(async () => fireEvent.click(within(pieces()[2]).getByRole("button", { name: "Stop writing" })));
  await waitFor(() => expect(within(pieces()[2]).getByRole("button", { name: "Create a file…" })).toBeEnabled());
  expect(useSettingsStore.getState().robotCode.java.homes).toEqual({});
  expect(source("frc/robot/AutoPoses.java")).toContain("public final class AutoPoses {");
});

it("reads and lists only the constants files of the open robot project", async () => {
  const other = join(folder, "OtherRobot", "src/main/java");
  mkdirSync(join(other, "frc/robot"), { recursive: true });
  writeFileSync(join(other, "frc/robot/Constants.java"),
    "package frc.robot;\npublic class Constants {\n  public static final double massKg = 54;\n  public static final double widthM = 0.7;\n}\n");
  useConstantStore.setState({ connection: { root: other, paths: ["frc/robot/Constants.java"], auto: true }, catalog: null, error: null, loading: false });
  try {
    render(<RobotCodeScreen />);
    await waitFor(() => expect(chip("RobotContainer.java")).toBe("2 changes"));
    expect(rows()).not.toContain("Constants.java");
    expect(desktop.calls.filter(({ cmd, args }) => cmd === "read_code_file" && String(args?.root).startsWith(join(folder, "OtherRobot")))).toEqual([]);
    fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
    for (const step of ["Next: Files", "Next: Drivetrain", "Next: Field & sensors"]) fireEvent.click(screen.getByRole("button", { name: step }));
    expect(screen.getByText("Connect a constants file on the Robot screen")).toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: "Back" }));
    fireEvent.click(screen.getByRole("button", { name: "Back" }));
    fireEvent.click(screen.getByRole("button", { name: "Back" }));
    // the project the files belong to lists them again.
    act(() => useSettingsStore.getState().update({ codebaseDir: other }));
    await waitFor(() => expect(rows()).toContain("Constants.java"));
  } finally {
    useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
  }
});


it("opens a selected file instead of leaving the setup guide over it", async () => {
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
  expect(screen.getByRole("region", { name: "Setup guide" })).toBeInTheDocument();
  fireEvent.click(file("FieldPoses.java"));
  expect(screen.queryByRole("region", { name: "Setup guide" })).toBeNull();
  expect(await screen.findByRole("region", { name: "FieldPoses.java code" })).toBeInTheDocument();
});


it("keeps an edited Robot config draft out of writes and requires Live update off to apply it", async () => {
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("TempoSetup.java")).toBe("1 change"));
  fireEvent.click(file("TempoSetup.java"));
  const template = source("frc/robot/RobotContainer.java");
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = screen.getByRole("textbox", { name: "TempoSetup.java draft editor" });
  changeCode(editor, codeValue(editor).replace(".withMass(54)", ".withMass(61)"));
  expect(screen.getByRole("button", { name: "Write 3 changes" })).toBeEnabled();
  expect(existsSync(join(code, "frc/robot/TempoSetup.java"))).toBe(false);
  fireEvent.click(screen.getByRole("button", { name: "Review draft" }));
  act(() => useCodeSyncStore.setState({ master: true, live: { setup: { scope: "", enabled: true } } }));
  expect(screen.getByRole("button", { name: "Apply to Robot" })).toBeDisabled();
  expect(screen.getByText("Turn off Robot config Live update to apply a draft.")).toBeInTheDocument();
  expect(source("frc/robot/RobotContainer.java")).toBe(template);
  expect(useRobotStore.getState().config.mass).toBe("54 kg");
});
