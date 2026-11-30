// game.toml Live update: the active game pack written to the robot project's
// deploy folder on each change while its own switch is on, with a backup and
// an Activity entry, and the Code screen saying what the robot's copy is
// behind by.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { deployScope, setLiveUpdate, setMasterLive, updateFile } from "./liveUpdate";
import { LIVE_FILES, parseSavedLive, useCodeSyncStore } from "./syncStore";
import { selectSyncSummary } from "./syncSummary";
import { packBehindSummary, packChanges } from "../packs/packDiff";
import { packView } from "../packs/packDoc";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeActivity } from "../robotCode/codeActivity";
import { codeFiles, type CodeFilesInput, type DeployState } from "../robotCode/codeFiles";
import { setWorkspaceActivity } from "../../workspace/activity";

const BASE = `[meta]
name = "Practice"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [4.0, 3.0]
maxM = [5.0, 5.0]
alliance = "blue"
`;
const zone = (id: string, x: number) => `\n[[regions]]\nid = "${id}"\nshape = "rectangle"\nminM = [${x}, 3.0]\nmaxM = [${x + 1}, 5.0]\nalliance = "neutral"\neffect = "avoid"\n`;
const EDITED = BASE.replace("maxM = [5.0, 5.0]", "maxM = [5.5, 5.0]") + zone("keepOut", 7.5) + zone("trench", 10);

let copy: string | null = null;
const writes: { expectedContents: string | null; contents: string }[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, unknown>) => {
  if (command === "read_deploy_pack") return copy;
  if (command === "write_deploy_pack") {
    expect(args.expectedContents ?? null).toBe(copy);
    const replaced = copy;
    copy = args.contents as string;
    writes.push({ expectedContents: (args.expectedContents ?? null) as string | null, contents: copy });
    return { changed: true, backupPath: replaced === null ? null : "/backups/game.toml", backupId: replaced === null ? null : "1700000000000-1" };
  }
  return undefined;
});

function activate(toml: string) {
  const doc = { id: "practice", name: "Practice", toml, createdAt: 0, updatedAt: 0 };
  usePackStore.setState({ packs: { practice: doc as never }, activePackId: "practice" });
}

beforeEach(() => {
  localStorage.clear(); copy = null; writes.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot/src/main/java" }, true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useCodeActivity.setState({ entries: [] });
  activate(BASE);
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe("what the robot's field copy is behind by", () => {
  it("counts shapes added, changed and removed per category, in the Field screen's words", () => {
    expect(packChanges(packView(BASE)!, packView(EDITED)!)).toEqual(["1 obstacle changed", "2 avoid zones added"]);
    expect(packBehindSummary(BASE, EDITED)).toBe("1 obstacle changed, 2 avoid zones added in Field.");
    expect(packBehindSummary(EDITED, BASE)).toBe("1 obstacle changed, 2 avoid zones removed in Field.");
    expect(packBehindSummary(BASE, BASE + zone("keepOut", 7.5))).toBe("1 avoid zone added in Field.");
  });

  it("names field-wide changes before shapes", () => {
    const resized = BASE.replace("lengthM = 16.541", "lengthM = 17").replace('name = "Practice"', 'name = "Week 2"');
    expect(packBehindSummary(BASE, resized)).toBe("Renamed to Week 2, field size changed in Field.");
  });

  it("says nothing with no copy yet, a copy that does not parse, or a change only in comments", () => {
    expect(packBehindSummary(null, BASE)).toBeNull();
    expect(packBehindSummary("[meta\nname = ", BASE)).toBeNull();
    expect(packBehindSummary(BASE, `# a note\n${BASE}`)).toBeNull();
  });
});

describe("game.toml Live update", () => {
  it("is off by default, and the switch for every file leaves it off", async () => {
    expect(LIVE_FILES).toContain("deploy");
    await setMasterLive(true);
    expect(useCodeSyncStore.getState().live.deploy?.enabled).toBeFalsy();
    await updateFile("deploy");
    expect(writes).toEqual([]);
  });

  it("writes the active pack once turned on, then again after each change, with a backup and an Activity entry", async () => {
    await setLiveUpdate("deploy", true);
    expect(useCodeSyncStore.getState().live.deploy).toMatchObject({ enabled: true, scope: deployScope() });
    expect(copy).toBe(usePackStore.getState().getActivePackToml());
    expect(writes).toHaveLength(1);
    expect(useCodeActivity.getState().entries[0]).toMatchObject({ title: "Live update wrote game.toml", detail: `src/main/deploy/tempo/game.toml created.` });
    activate(EDITED);
    await updateFile("deploy");
    expect(copy).toBe(usePackStore.getState().getActivePackToml());
    expect(useCodeActivity.getState().entries[0]).toMatchObject({
      title: "Live update wrote game.toml", detail: "1 obstacle changed, 2 avoid zones added in Field. Backup kept.", actions: ["restore-backup"],
      backup: { root: "/robot", path: "src/main/deploy/tempo/game.toml", id: "1700000000000-1" },
    });
    expect(useCodeSyncStore.getState().status.deploy).toMatchObject({ state: "synced", message: "Up to date" });
    await updateFile("deploy");
    expect(writes).toHaveLength(2);
  });

  it("writes nothing when the robot already has the field", async () => {
    copy = usePackStore.getState().getActivePackToml();
    await setLiveUpdate("deploy", true);
    expect(writes).toEqual([]);
    expect(useCodeActivity.getState().entries).toEqual([]);
  });

  it("pauses when the robot project changes, and counts as a file that needs you", async () => {
    await setLiveUpdate("deploy", true);
    useSettingsStore.getState().update({ codebaseDir: "/other/src/main/java" });
    activate(EDITED);
    await updateFile("deploy");
    expect(useCodeSyncStore.getState().live.deploy?.paused).toBe("scope");
    expect(writes).toHaveLength(1);
    expect(selectSyncSummary(useCodeSyncStore.getState()).needs).toBe(1);
  });

  it("refuses to turn on with no game pack", async () => {
    usePackStore.setState({ packs: {}, activePackId: null });
    await setLiveUpdate("deploy", true);
    expect(useCodeSyncStore.getState().status.deploy).toMatchObject({ state: "blocked", message: "Select a game pack first." });
    expect(useCodeSyncStore.getState().live.deploy?.enabled).toBeFalsy();
  });

  it("keeps its saved switch", () => {
    expect(parseSavedLive({ version: 3, master: true, files: { deploy: { enabled: true, scope: "s" } } }).files.deploy).toEqual({ enabled: true, scope: "s" });
  });
});

describe("the game.toml row", () => {
  const input = (deploy: DeployState, patch: Partial<CodeFilesInput> = {}): CodeFilesInput => ({
    desktop: true, root: "/robot/src/main/java", lang: "java", generated: [], pieces: [], generationError: null,
    previews: null, master: true, live: {}, status: {}, pending: {}, statusText: (status) => String(status.message), readBack: {}, removed: null,
    forgettable: () => false, deploy, constants: [], bindings: null, paths: {}, autos: {}, ...patch,
  });
  const deploy: DeployState = { copy: BASE, contents: EDITED, path: "src/main/deploy/tempo/game.toml", root: "/robot" };
  const row = (patch: Partial<CodeFilesInput> = {}, state = deploy) => codeFiles(input(state, patch)).find((file) => file.id === "deploy")!;

  it("is behind, not live, with what changed in Field and Copy field", () => {
    const file = row();
    expect(file.sync).toBe("deploy");
    expect(file.chip).toEqual({ text: "Not live · differs", tone: "accent" });
    expect(file.card).toMatchObject({ title: "The robot's field is behind", lines: [
      { key: "In Field:", text: "1 obstacle changed, 2 avoid zones added." },
      { text: "Live update is off for this file. Copy the field to update the robot." }],
      actions: [{ id: "copy-field", label: "Copy field", tutorial: "code-copy-field" }] });
  });

  it("writes in a moment while Live update is on and a change waits", () => {
    const file = row({ live: { deploy: { enabled: true, scope: "s" } }, pending: { deploy: Date.now() + 1000 } });
    expect(file.chip.tone).toBe("accent");
    expect(file.card).toMatchObject({ title: "Writing in a moment", lines: [{ key: "In Field:" }],
      actions: [{ id: "copy-field", label: "Write now" }] });
  });

  it("is up to date when the copies match, and needs you when Live update stopped", () => {
    expect(row({}, { ...deploy, copy: EDITED }).chip.text).toBe("Up to date");
    const stopped = row({ live: { deploy: { enabled: true, scope: "s" } }, status: { deploy: { state: "blocked", message: "The deploy pack changed outside Tempo." } } });
    expect(stopped.needs).toBe(true);
    expect(stopped.card).toMatchObject({ title: "Live update stopped", actions: [{ id: "copy-field", label: "Try again" }] });
  });
});

describe("game.toml Live update guards", () => {
  it("does not copy a TOML draft that does not parse", async () => {
    await setLiveUpdate("deploy", true);
    activate(`${BASE}\nlengthM = [`);
    await updateFile("deploy");
    expect(writes).toHaveLength(1);
    expect(useCodeSyncStore.getState().status.deploy).toMatchObject({ state: "blocked" });
  });

  it("keeps the code files off when the switch for every file comes back with only game.toml on", async () => {
    await setLiveUpdate("deploy", true);
    await setMasterLive(false);
    await setMasterLive(true);
    expect(useCodeSyncStore.getState().live.autos?.enabled).toBeFalsy();
    expect(useCodeSyncStore.getState().master).toBe(true);
  });
});

describe("mirroring in the field summary", () => {
  it("counts mirror = false on a shape that mirrored by default as a change", () => {
    expect(packBehindSummary(BASE, BASE.replace('alliance = "blue"\n', 'alliance = "blue"\nmirror = false\n'))).toBe("1 obstacle changed in Field.");
    expect(packBehindSummary(BASE, BASE.replace('alliance = "blue"\n', 'alliance = "blue"\nmirror = true\n'))).toBeNull();
  });
});

describe("field center in the summary", () => {
  it("counts a field center moved at the same size", () => {
    const centered = (x: number) => BASE.replace('symmetry = "rotational"', `symmetry = "rotational"\nfieldCenterM = [${x}, 4.0]`);
    expect(packBehindSummary(centered(8), centered(7))).toBe("Field settings changed in Field.");
  });
});
