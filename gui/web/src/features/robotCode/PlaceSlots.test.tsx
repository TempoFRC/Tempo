import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fakeDesktop, type FakeDesktop } from "../../test/fakeDesktop";
import { PRACTICE_ROBOT, PRACTICE_TEMPLATE } from "../../tutorial/practiceProject";
import { RobotCodeScreen } from "./RobotCodeScreen";
import { useCodeScreenStore } from "./codeScreenStore";
import { useCodeActivity } from "./codeActivity";
import { checkReadBack, useReadBackStore } from "./readBack";
import { useWorkspaceTracking } from "./writtenFiles";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { DEPOT_RUN } from "../../code/testFixtures";
import { insertedDestinations } from "../../test/destinations";

vi.mock("../sync/liveUpdate", async (load) => ({ ...await load<typeof import("../sync/liveUpdate")>(),
  setLiveUpdate: vi.fn(async () => {}), setMasterLive: vi.fn(async () => {}) }));

let desktop: FakeDesktop;
let folder: string;
let code: string;

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  folder = mkdtempSync(join(tmpdir(), "tempo-place-"));
  for (const file of PRACTICE_TEMPLATE) {
    mkdirSync(dirname(join(folder, file.path)), { recursive: true });
    writeFileSync(join(folder, file.path), file.contents);
  }
  code = join(folder, PRACTICE_ROBOT, "src/main/java");
  desktop = fakeDesktop();
  vi.stubGlobal("__TAURI__", { core: { invoke: desktop.invoke } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: {} });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: code, newCodeTracking: true }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  usePoseStore.setState({ poses: {} });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null, found: null });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeActivity.setState({ entries: [] });
  useWorkspaceTracking.setState({ files: {} });
  useEditorStore.setState({ screen: { view: "code" } });
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  desktop.dispose();
  rmSync(folder, { recursive: true, force: true });
});

const file = (name: string) => screen.getAllByRole("option").find((row) => row.textContent?.includes(name))!;
const chip = (name: string) => file(name).querySelector(".rcode-chip")!.textContent;
const CONTAINER = "frc/robot/RobotContainer.java";
const source = (path: string) => readFileSync(join(code, path), "utf8");

async function writeFirst() {
  render(<RobotCodeScreen section="autos" />);
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("2 changes"));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write 4 changes" })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
}

it("lists the file's real spots, and moves the block on the next write", async () => {
  await writeFirst();
  fireEvent.click(screen.getByRole("button", { name: "Place" }));
  const outline = await screen.findByRole("list", { name: "Outline of RobotContainer.java" });
  expect(screen.getByText("Click a spot to move the block there. Nothing is added to your file to mark it.")).toBeInTheDocument();
  expect(within(outline).getByText("Here now")).toBeInTheDocument();
  for (const label of ["As fields at the top of the class", "Start of the constructor, before configureBindings()",
    "End of the constructor, after configureBindings()", "A new method, buildAutos(), called at the end of the constructor"]) {
    expect(within(outline).getByRole("button", { name: `Put it here · ${label}` })).toBeInTheDocument();
  }
  fireEvent.click(within(outline).getByRole("button", { name: "Put it here · End of the constructor, after configureBindings()" }));
  expect(within(outline).getByText("Moves here")).toBeInTheDocument();
  expect(screen.getByText("Moving it rewrites RobotContainer.java once. A backup is kept.")).toBeInTheDocument();
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Done" })));
  await waitFor(() => expect(screen.getByText("Moves on the next write", { selector: ".rcode-card__title span" })).toBeInTheDocument());
  const region = screen.getByRole("region", { name: "RobotContainer.java code" }).closest(".source-editor") as HTMLElement;
  expect(region.querySelectorAll(".source-editor__added-line").length).toBeGreaterThan(0);
  expect(within(region).getAllByText(/Moves on the next write/).length).toBeGreaterThan(0);
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Write now" })));
  await waitFor(() => expect(source(CONTAINER)).toMatch(/configureBindings\(\);\n    Composer depotRun = Composer\n/));
  expect(source(CONTAINER)).not.toContain("public final Composer");
});

it("asks to be pointed to a block it can't tell apart from a copy, and takes the one chosen", async () => {
  await writeFirst();
  const written = source(CONTAINER);
  const start = written.indexOf("  public final Composer depotRun");
  const end = written.indexOf(";\n", start) + 2;
  const block = written.slice(start, end);
  // the block cut and pasted into two other classes: two identical copies, so neither is known to be Tempo's.
  writeFileSync(join(code, CONTAINER), `${written.slice(0, start)}${written.slice(end)}\nclass Helpers {\n${block}}\n\nclass Extras {\n${block}}\n`);
  await act(async () => { await checkReadBack(["autos"]); });
  await waitFor(() => expect(screen.getByText("Tempo can't find its block")).toBeInTheDocument());
  expect(chip("RobotContainer.java")).toBe("Needs you");
  expect(chip("FieldPoses.java")).not.toBe("Needs you");
  fireEvent.click(screen.getByRole("button", { name: "Point to it in Place" }));
  // the outline shows the file as it is now, once the project is read again.
  const outline = await screen.findByRole("list", { name: "Outline of RobotContainer.java" });
  await waitFor(() => expect(within(outline).getByText("class Helpers {")).toBeInTheDocument(), { timeout: 3000 });
  expect(screen.getByText("Tempo can't find its block. Choose where it is now, or a spot to place it again.")).toBeInTheDocument();
  expect(within(outline).getByRole("button", { name: "Place it again here · End of the constructor, after configureBindings()" })).toBeInTheDocument();
  const here = within(outline).getAllByRole("button", { name: "It's here" });
  expect(here).toHaveLength(2);
  await act(async () => fireEvent.click(here[0]));
  await waitFor(() => expect(useCodeActivity.getState().entries[0]?.title).toBe("Pointed Tempo to its autos in RobotContainer.java"));
  await act(async () => { await checkReadBack(["autos"]); });
  expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
  // Tempo tracks the copy chosen; the other copy is the team's code, which defines the same auto again.
  await waitFor(() => expect(screen.queryByText("Tempo can't find its block")).toBeNull(), { timeout: 3000 });
  expect(screen.getByText("Tempo can't write this file")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Pointed Tempo to its autos in RobotContainer.java")).toBeInTheDocument();
});
