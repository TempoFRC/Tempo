import { readFileSync, readdirSync } from "node:fs";
import { resolve } from "node:path";
import { cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeAll, beforeEach, expect, test, vi } from "vitest";
import { desktopHost, invoke, isTauri } from "../../platform/tauriBridge";
import { repoRoot, wasmPackageDir } from "../../test/paths";
import { buildWorkspace, parseWorkspace } from "../../workspace/workspace";
import { BUNDLED_PACKS } from "../packs/bundledRegistry";
import { usePackStore } from "../packs/packStore";
import { usePackEditorStore } from "../packs/packEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { CopyToRobot, useDeployPackMatch } from "../packs/deployPack";
import { PlannerContext } from "../../planner/plannerContext";
import { normalizePack } from "../../planner/normalizePack";
import type { PlannerService } from "../../planner/types";

function CopyButton() {
  return <CopyToRobot deploy={useDeployPackMatch()} />;
}
/** Field's Copy to robot, with the app's planner reading packs through the core. */
function DeployPackSync() {
  const planner = { parsePack: async (toml: string) => normalizePack(wasm.parse_pack(toml)) } as unknown as PlannerService;
  return <PlannerContext.Provider value={planner}><CopyButton /></PlannerContext.Provider>;
}

vi.mock("../../platform/tauriBridge", () => ({ invoke: vi.fn(), isTauri: vi.fn(), desktopHost: vi.fn(), writeFile: vi.fn(), readFile: vi.fn() }));
vi.mock("./codeSync", () => ({ withSourceLock: (run: () => Promise<void>) => run() }));

const fields = resolve(repoRoot, "tests/fixtures/planning/fields");
const corpus = [
  ...BUNDLED_PACKS.map(({ id, toml }) => ({ name: `bundled ${id}`, toml })),
  ...readdirSync(fields).filter((name) => name.endsWith(".toml")).map((name) => ({ name, toml: readFileSync(resolve(fields, name), "utf8") })),
  ...["gui/web/src/tutorial/practice-pack.toml", "website/public/examples/reefscape-2025.toml"]
    .map((name) => ({ name, toml: readFileSync(resolve(repoRoot, name), "utf8") })),
];
let wasm: typeof import("@pkg/wasm.js");
beforeAll(async () => {
  wasm = await import("@pkg/wasm.js");
  wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});
beforeEach(() => {
  localStorage.clear();
  vi.resetAllMocks();
  vi.mocked(isTauri).mockReturnValue(false);
  // the desktop app, where Field has Copy to robot.
  vi.mocked(desktopHost).mockReturnValue(true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useSettingsStore.setState({ codebaseDir: "/robot" });
});
afterEach(cleanup);

test.each(corpus)("$name retains file bytes through import, reload, preview, and deploy", async ({ toml }) => {
  const doc = usePackStore.getState().addPackToml(toml);
  usePackStore.getState().setActivePack(doc.id);
  const editor = usePackEditorStore.getState;
  editor().load(doc);
  editor().save(false);
  editor().save();
  editor().setToml(`${toml}\n# field survey\n`);
  editor().save();
  editor().undo();
  editor().save();
  expect(editor().toml).toBe(toml);
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  expect(usePackStore.getState().packs[doc.id].toml).toBe(toml);
  const workspace = parseWorkspace(JSON.stringify(buildWorkspace(0)));
  expect(workspace.ok).toBe(true);
  if (!workspace.ok) throw new Error(workspace.error);
  usePackStore.getState().replaceAll(workspace.bundle.packs);
  const plannerInput = usePackStore.getState().getActivePackToml();
  expect(plannerInput).toBe(toml);
  // parse_pack uses the same tempo_core::parse_game_pack loader as tempo_load_pack.
  expect(wasm.parse_pack(plannerInput!)).toBe(wasm.parse_pack(toml));

  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(invoke).mockImplementation(async (cmd) => (cmd === "read_deploy_pack" ? null : { changed: true, backupPath: null }) as never);
  render(<DeployPackSync />);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByLabelText("Deploy pack preview")).toHaveValue(toml);
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("write_deploy_pack", {
    root: "/robot", expectedContents: null, contents: toml,
  }));
  await screen.findByText("Field copied.");
});

test.each(BUNDLED_PACKS.flatMap((pack) => [false, true].map((emptyLegacy) => ({ ...pack, emptyLegacy }))))(
  "fresh hydration plans and deploys $id with empty legacy storage $emptyLegacy", async ({ id, toml, emptyLegacy }) => {
  if (emptyLegacy) localStorage.setItem("tempo.packs.v2", "{}");
  await usePackStore.getState().hydrate();
  usePackStore.getState().setActivePack(`preset-${id}`);
  const stored = usePackStore.getState().packs[`preset-${id}`];
  expect(stored.toml).toBe(toml);
  expect(stored.presetSource).toBe(toml);
  expect(usePackStore.getState().getActivePackToml()).toBe(toml);
  expect(wasm.parse_pack(usePackStore.getState().getActivePackToml()!)).toBe(wasm.parse_pack(toml));
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(invoke).mockImplementation(async (cmd) => (cmd === "read_deploy_pack" ? toml : { changed: false, backupPath: null }) as never);
  render(<DeployPackSync />);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByLabelText("Deploy pack preview")).toHaveValue(toml);
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await screen.findByText("The robot project already has this field.");
  expect(invoke).toHaveBeenCalledWith("write_deploy_pack", { root: "/robot", expectedContents: toml, contents: toml });
});

test.each(BUNDLED_PACKS)("an edited $id default deploys as edited, over the shipped copy", async ({ id, toml }) => {
  await usePackStore.getState().hydrate();
  const preset = `preset-${id}`;
  usePackStore.getState().setActivePack(preset);
  const edited = `${toml}\n[[obstacles]]\nid = "practiceWall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [1.5, 1.5]\n`;
  usePackStore.getState().setPackToml(preset, edited);
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  expect(usePackStore.getState().packs[preset].toml).toBe(edited);
  expect(usePackStore.getState().getActivePackToml()).toBe(edited);
  expect(wasm.parse_pack(edited)).not.toBe(wasm.parse_pack(toml));
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(invoke).mockImplementation(async (cmd) => (cmd === "read_deploy_pack" ? toml : { changed: true, backupPath: null }) as never);
  render(<DeployPackSync />);
  fireEvent.click(screen.getByRole("button", { name: "Copy to robot" }));
  expect(await screen.findByLabelText("Deploy pack preview")).toHaveValue(edited);
  fireEvent.click(screen.getByRole("button", { name: "Copy field" }));
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("write_deploy_pack", { root: "/robot", expectedContents: toml, contents: edited }));
});
