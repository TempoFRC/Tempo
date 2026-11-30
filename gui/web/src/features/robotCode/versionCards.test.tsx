// The Code screen's version-pick buttons, the My code wins controls, the cards
// of an import Undo can put back, and the Robot screen's import notice.
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fakeDesktop, type FakeDesktop } from "../../test/fakeDesktop";
import { PRACTICE_ROBOT, PRACTICE_TEMPLATE } from "../../tutorial/practiceProject";
import { RobotCodeScreen } from "./RobotCodeScreen";
import { RobotCodeSettings } from "./RobotCodeSettings";
import { useCodeScreenStore } from "./codeScreenStore";
import { useCodeActivity } from "./codeActivity";
import { useReadBackStore } from "./readBack";
import { noteImport, useImportStore } from "./importEvents";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { ImportToast } from "../robot/ImportToast";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { measurement } from "../../units/measurements";
import { takeFileVersion } from "./readBack";
import { undoImport } from "./codeImports";
import { insertedDestinations } from "../../test/destinations";

vi.mock("./readBack", async (load) => ({ ...await load<typeof import("./readBack")>(), takeFileVersion: vi.fn(async () => {}) }));
vi.mock("./codeImports", async (load) => ({ ...await load<typeof import("./codeImports")>(),
  undoImport: vi.fn(async () => "Put 0.0508 m back for Wheel radius. Live update writes Tempo's version to Drivetrain.java and keeps a backup.") }));

let desktop: FakeDesktop;
let folder: string;

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  folder = mkdtempSync(join(tmpdir(), "tempo-version-cards-"));
  for (const file of PRACTICE_TEMPLATE) {
    mkdirSync(dirname(join(folder, file.path)), { recursive: true });
    writeFileSync(join(folder, file.path), file.contents);
  }
  desktop = fakeDesktop();
  vi.stubGlobal("__TAURI__", { core: { invoke: desktop.invoke } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: join(folder, PRACTICE_ROBOT, "src/main/java") }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  usePoseStore.setState({ poses: {} });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeActivity.setState({ entries: [] });
  useEditorStore.setState({ screen: { view: "code" } });
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  desktop.dispose();
  rmSync(folder, { recursive: true, force: true });
});

const conflict = { state: "conflict" as const, file: "RobotContainer.java", versions: true as const,
  message: "depotSweep changed in both Tempo and RobotContainer.java. Pick a version, or undo one of the two changes." };

it("offers both versions and My code wins on a conflict both sides made", async () => {
  useReadBackStore.setState({ status: { autos: conflict } });
  render(<RobotCodeScreen />);
  const card = screen.getByText("Depot Sweep changed in this file and in Tempo").closest(".rcode-card") as HTMLElement;
  expect(within(card).getAllByRole("button").map((button) => button.textContent))
    .toEqual(["Use the file's version", "Use Tempo's version", "Always use my code", "Open in Autos"]);
  expect(within(card).getByRole("button", { name: "Use the file's version" })).toBeEnabled();
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "Use the file's version" })));
  expect(takeFileVersion).toHaveBeenCalledWith("autos");
  expect(useSettingsStore.getState().bothChange).toBe("ask");
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "Always use my code" })));
  expect(useSettingsStore.getState().bothChange).toBe("code");
  expect(takeFileVersion).toHaveBeenCalledTimes(2);
});

it("keeps the Ask me card for other conflicts", () => {
  useReadBackStore.setState({ status: { autos: { state: "conflict", file: "RobotContainer.java",
    message: "Depot Sweep has unsaved changes in the editor. Save or undo them to import RobotContainer.java." } } });
  render(<RobotCodeScreen />);
  expect(screen.getByText("Changed in this file and in Tempo")).toBeInTheDocument();
  expect(screen.queryByRole("button", { name: "Use the file's version" })).toBeNull();
});

it("shows an import My code wins made, with Undo", async () => {
  const id = noteImport({ source: "autos", file: "RobotContainer.java", names: ["Depot Sweep"], changes: [],
    undo: { kind: "documents", paths: {}, autos: {} },
    resolved: { by: "policy", key: "k", tracking: undefined, after: { text: "" }, source: "" } });
  useReadBackStore.setState({ status: { autos: { state: "imported", file: "RobotContainer.java", importId: id, message: "Imported 1 edit from RobotContainer.java." } } });
  render(<RobotCodeScreen section="autos" />);
  await waitFor(() => expect(screen.getByText("Imported Depot Sweep from this file")).toBeInTheDocument());
  expect(screen.getByText("Your code won:")).toBeInTheDocument();
  const undo = screen.getByRole("button", { name: "Undo" });
  expect(undo).toHaveAttribute("title", "Puts the Tempo edit back and shows the conflict");
  await act(async () => fireEvent.click(undo));
  expect(undoImport).toHaveBeenCalledWith(id);
});

it("sets who wins for the project and for one file", () => {
  render(<><RobotCodeScreen section="autos" /><RobotCodeSettings /></>);
  const details = screen.getByRole("group", { name: "RobotContainer.java settings" });
  const select = within(details).getByLabelText("If both change");
  expect(select).toBeEnabled();
  expect(within(details).getByText("Tempo stops and asks you to pick a version")).toBeInTheDocument();
  const wins = screen.getByRole("radiogroup", { name: "Who wins" });
  fireEvent.click(within(wins).getByRole("radio", { name: "My code wins" }));
  expect(useSettingsStore.getState().bothChange).toBe("code");
  expect(screen.getByRole("region", { name: "Edits in the robot code" })).toBeInTheDocument();
  expect(within(screen.getByRole("group", { name: "RobotContainer.java settings" })).getByText("The file's version is imported, with Undo")).toBeInTheDocument();
});

it("shows the Robot screen's import notice with Undo import and Show in Code", async () => {
  noteImport({ source: "config", file: "Drivetrain.java", names: ["Wheel radius"],
    changes: [{ label: "Wheel radius", card: "Wheels", before: [measurement(0.0508, "m")], after: [measurement(0.05, "m")] }],
    undo: { kind: "config", before: { config: DEFAULT_ROBOT, limits: { maxV: 1, maxA: 1, maxC: 1 } }, after: { config: DEFAULT_ROBOT, limits: { maxV: 1, maxA: 1, maxC: 1 } } } });
  render(<ImportToast />);
  const toast = screen.getByRole("status", { name: "Robot setup imported" });
  expect(toast).toHaveTextContent("Imported 1 edit from Drivetrain.java");
  expect(toast).toHaveTextContent("Wheel radius changed in the file: 0.051 m → 0.05 m. Robot › Wheels now shows the new value.");
  await act(async () => fireEvent.click(within(toast).getByRole("button", { name: "Undo import" })));
  expect(toast).toHaveTextContent("Live update writes Tempo's version to Drivetrain.java and keeps a backup.");
  expect(within(toast).queryByRole("button", { name: "Undo import" })).toBeNull();
  fireEvent.click(within(toast).getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status", { name: "Robot setup imported" })).toBeNull();
});
