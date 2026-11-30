import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CopyToRobot, DeployMatchText, deployPackPath, useDeployPackMatch } from "./deployPack";
import { desktopHost, invoke, isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore } from "./packStore";
import { DEFAULT_BUNDLED_PACK } from "./bundledRegistry";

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
