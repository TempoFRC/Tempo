import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterEach, beforeAll, beforeEach, describe, expect, it, vi } from "vitest";
import { CopyToRobot, DeployMatchText, deployPackPath, robotPackOverride, useDeployPackMatch } from "./deployPack";
import { desktopHost, invoke, isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore } from "./packStore";
import { BUNDLED_PACKS, DEFAULT_BUNDLED_PACK } from "./bundledRegistry";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useProjectFactsStore, type ProjectFacts } from "../robotCode/projectFacts";
import { copyField } from "../robotCode/codeProject";
import { PlannerContext } from "../../planner/plannerContext";
import { normalizePack } from "../../planner/normalizePack";
import type { PlannerService } from "../../planner/types";
import { wasmPackageDir } from "../../test/paths";

/** the Field screen's parts that use the comparison: the panel footer's status and the header button. */
function DeployPackSync() {
  const deploy = useDeployPackMatch();
  return <><DeployMatchText deploy={deploy} /><CopyToRobot deploy={deploy} /></>;
}

vi.mock("../../platform/tauriBridge", () => ({ invoke: vi.fn(), isTauri: vi.fn(), desktopHost: vi.fn(), writeFile: vi.fn(), readFile: vi.fn() }));
vi.mock("../sync/codeSync", () => ({ withSourceLock: (run: () => Promise<void>) => run() }));
beforeEach(() => {
  vi.resetAllMocks();
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(desktopHost).mockReturnValue(true);
  useSettingsStore.setState({ codebaseDir: "/robot", defaultLang: "java" });
  usePackStore.setState({ activePackId: "selected", packs: { selected: {
    id: "selected", toml: DEFAULT_BUNDLED_PACK.toml, createdAt: 0, updatedAt: 0,
  } } });
});
afterEach(cleanup);

/** the core's own reading of a pack, as the app's planner gives it. */
let core: Pick<PlannerService, "parsePack">;
beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  core = { parsePack: async (toml) => normalizePack(generated.parse_pack(toml)) };
});

// the same obstacle twice: the editor's reading draws it, and the core refuses the duplicate id.
const WALL = `\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [4.0, 3.0]\nmaxM = [5.0, 5.0]\nalliance = "blue"\n`;
const REFUSED = DEFAULT_BUNDLED_PACK.toml + WALL + WALL;

const deploy = (copy: string | null | Error, write: unknown = { changed: true, backupPath: null }) =>
  vi.mocked(invoke).mockImplementation(async (cmd) => {
    if (cmd !== "read_deploy_pack") return write as never;
    if (copy instanceof Error) throw copy;
    return copy as never;
  });

it.each([null, "previous pack"])("previews and writes with the reviewed baseline %s", async (expectedContents) => {
  deploy(expectedContents, { changed: true, backupPath: "/backup/pack.bak" });
  render(<DeployPackSync />);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  const preview = await screen.findByLabelText("Deploy pack preview");
  expect(preview).toHaveValue(DEFAULT_BUNDLED_PACK.toml);
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("write_deploy_pack", {
    root: "/robot", expectedContents, contents: DEFAULT_BUNDLED_PACK.toml,
  }));
  expect(await screen.findByRole("status")).toHaveTextContent("Backup: /backup/pack.bak");
  // the copy is checked again once written.
  await waitFor(() => expect(vi.mocked(invoke).mock.calls.filter(([cmd]) => cmd === "read_deploy_pack").length).toBeGreaterThanOrEqual(3));
});

it.each([
  [DEFAULT_BUNDLED_PACK.toml, "Matches the robot project", "same"],
  ["older pack", "Differs from the robot project's copy", "different"],
  [null, "Not in the robot project", "missing"],
  [new Error("Another TOML file exists in deploy/tempo."), "Cannot read the robot project's copy. Another TOML file exists in deploy/tempo.", "unreadable"],
] as const)("shows the target file and whether the robot project's copy matches (%#)", async (copy, text, match) => {
  deploy(copy);
  render(<DeployPackSync />);
  expect(deployPackPath("java")).toBe("src/main/deploy/tempo/game.toml");
  expect(await screen.findByText(text)).toHaveAttribute("data-match", match);
  expect(invoke).toHaveBeenCalledWith("read_deploy_pack", { root: "/robot" });
});

it.each([
  ["java", "/team/robot/src/main/java", "/team/robot", "src/main/deploy/tempo/game.toml"],
  ["java", "/team/robot/src/main/java/frc/robot", "/team/robot", "src/main/deploy/tempo/game.toml"],
  ["cpp", "C:\\team\\robot\\src\\main\\cpp\\", "C:\\team\\robot", "src/main/deploy/tempo/game.toml"],
  ["cpp", "/team/robot/src/main/cpp/subsystems", "/team/robot", "src/main/deploy/tempo/game.toml"],
  ["python", "/team/robot", "/team/robot", "deploy/tempo/game.toml"],
] as const)("copies a %s project's field into the project that holds the robot folder %s", async (lang, folder, project, path) => {
  useSettingsStore.setState({ codebaseDir: folder, defaultLang: lang });
  const layout = lang === "python" ? { python: true } : {};
  deploy(null);
  render(<DeployPackSync />);
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("read_deploy_pack", { root: project, ...layout }));
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByRole("dialog", { name: "Copy field to robot project" })).toHaveTextContent(path);
  fireEvent.click(await screen.findByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("write_deploy_pack",
    { root: project, expectedContents: null, contents: DEFAULT_BUNDLED_PACK.toml, ...layout }));
});

it("asks for a robot folder before it can copy", () => {
  useSettingsStore.setState({ codebaseDir: "" });
  render(<DeployPackSync />);
  expect(screen.getByRole("button", { name: "Copy to robot" })).toBeDisabled();
  expect(screen.getByRole("button", { name: "Copy to robot" })).toHaveAttribute("title", "Choose the robot project on the Code screen");
  expect(invoke).not.toHaveBeenCalled();
});

it.each(["project", "pack", "selection"])("rejects a stale preview after a %s change", async (change) => {
  deploy(null);
  render(<DeployPackSync />);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  await screen.findByLabelText("Deploy pack preview");
  act(() => {
    if (change === "project") useSettingsStore.setState({ codebaseDir: "/other" });
    else if (change === "selection") usePackStore.setState({ activePackId: null });
    else usePackStore.setState((s) => ({ packs: { selected: { ...s.packs.selected, toml: s.packs.selected.toml + "\n" } } }));
  });
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(screen.getAllByRole("alert")[0]).toHaveTextContent("Preview the pack again"));
  expect(vi.mocked(invoke).mock.calls.some(([cmd]) => cmd === "write_deploy_pack")).toBe(false);
});

it("shows no Copy to robot in the browser build", () => {
  vi.mocked(isTauri).mockReturnValue(false);
  vi.mocked(desktopHost).mockReturnValue(false);
  render(<DeployPackSync />);
  expect(screen.queryByRole("button", { name: "Copy to robot" })).toBeNull();
  expect(invoke).not.toHaveBeenCalled();
});

it("cannot copy in the desktop app without project access, and says why", () => {
  vi.mocked(isTauri).mockReturnValue(false);
  render(<DeployPackSync />);
  expect(screen.getByRole("button", { name: "Copy to robot" })).toBeDisabled();
  expect(screen.getByRole("button", { name: "Copy to robot" })).toHaveAttribute("title", "Copying to a robot project needs the desktop app");
  expect(invoke).not.toHaveBeenCalled();
});

it("refuses to copy a pack the core refuses, with the core's reason, and keeps the robot's copy", async () => {
  usePackStore.setState({ activePackId: "selected", packs: { selected: { id: "selected", toml: REFUSED, createdAt: 0, updatedAt: 0 } } });
  deploy(DEFAULT_BUNDLED_PACK.toml);
  render(<PlannerContext.Provider value={core as PlannerService}><DeployPackSync /></PlannerContext.Provider>);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByRole("alert")).toHaveTextContent("duplicate obstacle id: wall");
  expect(screen.queryByLabelText("Deploy pack preview")).toBeNull();
  expect(vi.mocked(invoke).mock.calls.some(([cmd]) => cmd === "write_deploy_pack")).toBe(false);
});

it("the Code screen's and the setup guide's copy refuse the same pack", async () => {
  usePackStore.setState({ activePackId: "selected", packs: { selected: { id: "selected", toml: REFUSED, createdAt: 0, updatedAt: 0 } } });
  deploy(DEFAULT_BUNDLED_PACK.toml);
  await expect(copyField({ root: "/robot", path: deployPackPath("java"), copy: DEFAULT_BUNDLED_PACK.toml, contents: REFUSED }, core))
    .rejects.toThrow(/doesn't load: .*duplicate obstacle id: wall/);
  expect(vi.mocked(invoke).mock.calls.some(([cmd]) => cmd === "write_deploy_pack")).toBe(false);
  usePackStore.setState({ activePackId: "selected", packs: { selected: { id: "selected", toml: DEFAULT_BUNDLED_PACK.toml, createdAt: 0, updatedAt: 0 } } });
  await copyField({ root: "/robot", path: deployPackPath("java"), copy: null, contents: DEFAULT_BUNDLED_PACK.toml }, core);
  expect(invoke).toHaveBeenCalledWith("write_deploy_pack", { root: "/robot", expectedContents: DEFAULT_BUNDLED_PACK.toml, contents: DEFAULT_BUNDLED_PACK.toml });
});

it("a copy checked out with CRLF line endings or a byte-order mark matches", async () => {
  deploy(`\uFEFF${DEFAULT_BUNDLED_PACK.toml.replace(/\n/g, "\r\n")}`);
  render(<DeployPackSync />);
  expect(await screen.findByText("Matches the robot project")).toHaveAttribute("data-match", "same");
});

describe("the Robot screen's Game pack naming a bundled pack", () => {
  afterEach(() => useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) }));
  const gamePack = (id: string | undefined) => useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), tuning: id ? { gamePack: id } : undefined } });
  const active = (toml: string) => usePackStore.setState({ activePackId: "selected", packs: { selected: { id: "selected", toml, createdAt: 0, updatedAt: 0 } } });
  const edited = `${DEFAULT_BUNDLED_PACK.toml}\n[[obstacles]]\nid = "teamWall"\nshape = "rectangle"\nminM = [6.0, 1.0]\nmaxM = [6.5, 2.0]\n`;
  const reefscape = BUNDLED_PACKS.find((pack) => pack.id === "reefscape-2025")!;

  it("is the pack the robot plans on when it is another game or an edited copy, and none for the same field", () => {
    gamePack(DEFAULT_BUNDLED_PACK.id);
    active(DEFAULT_BUNDLED_PACK.toml.replace(/^name = .*$/m, 'name = "Our copy"'));
    expect(robotPackOverride(DEFAULT_BUNDLED_PACK.id, usePackStore.getState().packs.selected)).toBeNull();
    expect(robotPackOverride(undefined, usePackStore.getState().packs.selected)).toBeNull();
    active(edited);
    expect(robotPackOverride(DEFAULT_BUNDLED_PACK.id, usePackStore.getState().packs.selected)?.id).toBe(DEFAULT_BUNDLED_PACK.id);
    active(DEFAULT_BUNDLED_PACK.toml);
    expect(robotPackOverride(reefscape.id, usePackStore.getState().packs.selected)?.id).toBe(reefscape.id);
  });

  it("says so on the Field screen and in the copy dialog instead of Matches", async () => {
    gamePack(DEFAULT_BUNDLED_PACK.id);
    active(edited);
    deploy(edited);
    render(<DeployPackSync />);
    const status = await screen.findByText("The robot loads REBUILT 2026 from its config, not this copy");
    expect(status).toHaveAttribute("data-match", "override");
    fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
    expect(await screen.findByRole("dialog", { name: "Copy field to robot project" }))
      .toHaveTextContent("the robot config sets Game pack to REBUILT 2026, so the robot plans on that pack and ignores this file. Set Game pack to Default");
    act(() => gamePack(undefined));
    expect((await screen.findAllByText("Matches the robot project"))[0]).toHaveAttribute("data-match", "same");
  });

  /** the desktop project at /robot, built with this GradleRIO release. */
  const project = (gradleRio: string) => {
    deploy(DEFAULT_BUNDLED_PACK.toml);
    const packs = vi.mocked(invoke).getMockImplementation()!;
    vi.mocked(invoke).mockImplementation(async (cmd, ...rest) => cmd === "read_deploy_pack" || cmd === "write_deploy_pack"
      ? packs(cmd, ...rest) : Promise.reject(new Error("not read here")));
    const settings = useSettingsStore.getState();
    return () => act(() => useProjectFactsStore.setState({ reading: false,
      key: JSON.stringify([settings.codebaseDir, settings.defaultLang, settings.robotCode[settings.defaultLang]]),
      facts: { root: "/robot", lang: "java", gradleRio, robotpy: null, vendordeps: [], configure: null } as unknown as ProjectFacts }));
  };
  afterEach(() => useProjectFactsStore.setState({ facts: null, key: "", reading: false }));

  it("says the robot loads the field measured from the other origin its WPILib uses", async () => {
    gamePack(DEFAULT_BUNDLED_PACK.id);
    active(DEFAULT_BUNDLED_PACK.toml);
    const read = project("2027.1-1.0-beta");
    render(<DeployPackSync />);
    await screen.findByText("Matches the robot project");
    // the screen's own read of the project lands first.
    await waitFor(() => expect(useProjectFactsStore.getState().facts).not.toBeNull());
    read();
    expect(await screen.findByText("The robot loads REBUILT 2026 from its config, measured from the field center"))
      .toHaveAttribute("data-match", "override");
    fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
    const dialog = await screen.findByRole("dialog", { name: "Copy field to robot project" });
    expect(dialog).toHaveTextContent("so the robot plans on its own copy of that pack, measured from the field center, and ignores this file.");
    expect(dialog).not.toHaveTextContent("matches the editor");
  });

  it("says the robot ignores the file when its config loads the same field", async () => {
    gamePack(DEFAULT_BUNDLED_PACK.id);
    active(DEFAULT_BUNDLED_PACK.toml);
    const read = project("2026.2.1");
    render(<DeployPackSync />);
    await waitFor(() => expect(useProjectFactsStore.getState().facts).not.toBeNull());
    read();
    expect(await screen.findByText("Matches the robot project")).toHaveAttribute("data-match", "same");
    fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
    expect(await screen.findByRole("dialog", { name: "Copy field to robot project" }))
      .toHaveTextContent("so the robot plans on its own copy of that pack and ignores this file.");
  });
});

it("copies a pack written with quoted keys, literal strings and type as the robot loads it, and then matches", async () => {
  const authored = `[meta]\n"name" = 'Practice'\nyear = 2026\nversion = 1\n'fieldImage' = '/fields/practice.png'\n\n[field]\n"lengthIn" = 651.22\nwidthM = 8.069\norigin = 'alwaysBlue'\nsymmetry = "rotational"\n\n[[obstacles]]\n'id' = 'post'\ntype = 'circle'\n"centerIn" = [100, 100]\n'radiusIn' = 10\n`;
  usePackStore.setState({ activePackId: "selected", packs: { selected: { id: "selected", toml: authored, createdAt: 0, updatedAt: 0 } } });
  const contents = usePackStore.getState().getActivePackToml()!;
  expect(contents).toMatch(/^centerM = \[2\.54, 2\.54\]$/m);
  deploy(null);
  render(<PlannerContext.Provider value={core as PlannerService}><DeployPackSync /></PlannerContext.Provider>);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByLabelText("Deploy pack preview")).toHaveValue(contents);
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("write_deploy_pack", { root: "/robot", expectedContents: null, contents }));
  cleanup();
  deploy(contents);
  render(<DeployPackSync />);
  expect(await screen.findByText("Matches the robot project")).toHaveAttribute("data-match", "same");
});
