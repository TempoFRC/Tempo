// The setup file is two-way: an edit made in it is read back into Robot and
// kept by the next write, and an edit that cannot be read, or a change on
// both sides, leaves the file exactly as it is until a version is chosen.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { checkReadBack, readBackSetupFile, useReadBackStore } from "./readBack";
import { ExternalEditsError, previewRobotProject, writeRobotProject } from "./projectSync";
import { writeCodeFileNow } from "./codeProject";
import { workspaceRobotFiles } from "./workspaceFiles";
import { codeFiles, type CodeFilesInput } from "./codeFiles";
import { removeHome } from "./homes";
import { trackingKey, writtenFile } from "./writtenFiles";
import { useCodeActivity } from "./codeActivity";
import { useImportStore } from "./importEvents";
import { SETUP_FILE_NOTE } from "./projectFiles";
import { placement } from "./where";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { setLiveUpdate, updateFile } from "../sync/liveUpdate";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const backups: { path: string; contents: string }[] = [];
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
    const before = disk.get(args.path);
    const changed = before !== args.contents;
    if (command === "write_code_file" && changed) backups.push({ path: args.path, contents: before! });
    disk.set(args.path, args.contents);
    return { changed, backupPath: command === "write_code_file" && changed ? `/backups/${args.path.split("/").at(-1)}` : null,
      backupId: command === "write_code_file" && changed ? `000000000000${backups.length}-0` : null };
  }
  return undefined;
});

const setupFile = () => workspaceRobotFiles().files.find((file) => file.id === "setup")!;
const robot = () => useRobotStore.getState().config;
const status = () => useReadBackStore.getState().status.config;
const edit = (path: string, from: string | RegExp, to: string | ((found: string) => string)) => {
  const text = disk.get(path)!;
  expect(text).toMatch(typeof from === "string" ? new RegExp(from.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")) : from);
  disk.set(path, typeof to === "string" ? text.replace(from, to) : text.replace(from, to));
};
const massCall = (lang: Lang, kilograms: number | string) => lang === "java" ? `.withMass(${kilograms})` : `.with_mass(${kilograms})`;
/** the line that declares the config, which a second chain goes in front of. */
const DECLARATION: Record<Lang, string> = {
  java: "public static final TempoConfig CONFIG = new TempoConfig()",
  python: "CONFIG = (TempoConfig()",
  cpp: "inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}",
};
/** a second config chain, which read-back can't take as the file's one config. */
const SECOND_CHAIN: Record<Lang, string> = {
  java: "public static final TempoConfig SPARE = new TempoConfig();\n    ",
  python: "SPARE = TempoConfig()\n",
  cpp: "inline const tempo::TempoConfig kSpare = tempo::TempoConfig{};\n",
};
const UNREADABLE = /exactly one TempoConfig chain/;
/** a live supplier a team adds to the chain by hand, in each language's form. */
const LIVE_PID: Record<Lang, string> = {
  java: ".withPID(kP::get, kR::get)",
  python: ".with_pid(k_p.get, k_r.get)",
  cpp: ".with_pid([&] { return kP.Get(); }, [&] { return kR.Get(); })",
};
const FRAME_LINE = /^( *)\.with_?[fF]rame\(.*$/m;

/** the setup file's card, as the Code screen builds it from the project now. */
async function card() {
  const previews = new Map((await previewRobotProject(workspaceRobotFiles().files)).map((preview) => [preview.id, preview]));
  const sync = useCodeSyncStore.getState();
  const input: CodeFilesInput = { desktop: true, root: "/robot", lang: useSettingsStore.getState().defaultLang, generated: workspaceRobotFiles().files,
    pieces: workspaceRobotFiles().pieces, generationError: null, previews, master: sync.master, live: sync.live, status: sync.status, pending: sync.pending, statusText: (entry) => String(entry.message),
    readBack: useReadBackStore.getState().status, removed: null, forgettable: () => false, deploy: null, constants: [], bindings: null, paths: {}, autos: {} };
  return codeFiles(input).find((file) => file.id === "setup")!;
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); backups.length = 0; bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
  useCodeActivity.setState({ entries: [] });
  useProjectStore.setState({ paths: {}, autos: {} });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s setup file edited by hand", (lang: Lang) => {
  let path: string;
  beforeEach(async () => {
    useSettingsStore.getState().update({ defaultLang: lang });
    path = placement("setup", lang, useSettingsStore.getState().robotCode[lang])!.path;
    await writeRobotProject([setupFile()]);
    expect(disk.get(path)!.split("\n")[0]).toBe(`${lang === "python" ? "#" : "//"} ${SETUP_FILE_NOTE}`);
  });

  /** reads the edit back, checks Robot took it, and that the next write leaves the edited file as it is. */
  async function survives(check: () => void) {
    const edited = disk.get(path)!;
    await checkReadBack(["config"]);
    expect(status(), status()?.message).toMatchObject({ state: "imported" });
    check();
    expect(disk.get(path)).toBe(edited);
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(edited);
    // a later change in Robot is written over the adopted edit, which stays part of the config.
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.2 });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(lang === "java" ? ".withObstacleMargin(0.2)" : ".with_obstacle_margin(0.2)");
    check();
  }

  /** puts a second chain in the file, which leaves it unreadable until a version is chosen. */
  const addSecondChain = () => edit(path, DECLARATION[lang], `${SECOND_CHAIN[lang]}${DECLARATION[lang]}`);

  it("keeps an edited mass", async () => {
    edit(path, massCall(lang, 62), massCall(lang, 58.5));
    await survives(() => {
      expect(robot().mass).toBe("58.5 kg");
      expect(disk.get(path)).toContain(massCall(lang, 58.5));
    });
  });

  it("keeps an edited module: its gear ratio and motor", async () => {
    useRobotStore.getState().setRobot({ swervePreset: null });
    await writeCodeFileNow(setupFile());
    edit(path, /\.ratio\([\d.]+\)/, ".ratio(5.9)");
    edit(path, lang === "java" ? /DCMotor\.get\w+\(1\)/ : lang === "python" ? /DCMotor\.\w+\(1\)/ : /tempo::DcMotor::\w+\(\)/,
      lang === "java" ? "DCMotor.getNEO(1)" : lang === "python" ? "DCMotor.NEO(1)" : "tempo::DcMotor::neo()");
    await survives(() => {
      expect(robot().modules.every((module) => module.gearing === "5.9" && module.motor === "NEO")).toBe(true);
    });
  });

  it("keeps edited path limits", async () => {
    expect(disk.get(path)).not.toMatch(/with_?[lL]imits/);
    const head = lang === "java" ? "new LimitsConfigs()" : lang === "python" ? "LimitsConfigs()" : "tempo::LimitsConfigs{}";
    const member = lang === "java" ? ".maxVelocity(2.25)" : ".max_velocity(2.25)";
    const call = `${lang === "java" ? ".withLimits" : ".with_limits"}(${head}${member})`;
    // written where Tempo writes the call, with the import it needs, so the next write has nothing to change.
    edit(path, /^( *)(\.with_?[bB]umpers\(.*)(;|\))$/m, `$1$2\n$1${call}$3`);
    if (lang === "java") edit(path, "import com.tempo.config.BumperConfigs;", "import com.tempo.config.BumperConfigs;\nimport com.tempo.config.LimitsConfigs;");
    if (lang === "python") edit(path, "    BumperConfigs,\n", "    BumperConfigs,\n    LimitsConfigs,\n");
    await survives(() => {
      expect(useSettingsStore.getState().maxV).toBe(2.25);
      expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: false, maxA: true, maxC: true });
      expect(disk.get(path)).toContain(member);
    });
  });

  it("keeps an edited footprint: the frame and a bumper", async () => {
    edit(path, /(\.with_?[fF]rame)\([\d.]+, [\d.]+\)/, "$1(0.61, 0.72)");
    edit(path, /\.thickness\([\d.]+\)/, ".thickness(0.09)");
    await survives(() => {
      expect(robot().drivetrain).toMatchObject({ width: "0.61 m", length: "0.72 m" });
      expect(robot().bumper.front).toBe("0.09 m");
    });
  });

  it("keeps an option added by hand that Robot has a field for: the supply current limit", async () => {
    useRobotStore.getState().setRobot({ swervePreset: null });
    await writeCodeFileNow(setupFile());
    const call = lang === "java" ? ".supplyCurrentLimit(Amps.of(45))" : ".supply_current_limit(45)";
    edit(path, /(\.tread\([^)]*\))/, `$1${call}`);
    if (lang === "java") edit(path, "import com.tempo.config.TempoConfig;", "import com.tempo.config.TempoConfig;\nimport static edu.wpi.first.units.Units.Amps;");
    await checkReadBack(["config"]);
    expect(status(), status()?.message).toMatchObject({ state: "imported" });
    expect(robot().supplyCurrentLimit).toBe("45");
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(call);
    expect(robot().supplyCurrentLimit).toBe("45");
  });

  it("keeps a live supplier the team added through read-back, a GUI write and a hand edit", async () => {
    const key = trackingKey("/robot", lang, path);
    const kept = () => robot().keptCode?.[lang]?.calls.map((call) => call.text);
    // the team adds a line Tempo has no field for.
    edit(path, FRAME_LINE, `$&\n$1${LIVE_PID[lang]}`);
    const added = disk.get(path)!;
    const first = await readBackSetupFile();
    expect(first, typeof first === "object" ? first?.message : "").toMatchObject({ state: "imported" });
    expect(kept()).toEqual([LIVE_PID[lang]]);
    expect(robot().tuning?.pid).toBeUndefined();
    expect(disk.get(path)).toBe(added);
    expect(writtenFile(key, "setup")?.text).toBe(added);
    expect(writtenFile(key, "setup")?.setup).toContain(LIVE_PID[lang]);

    // a change made in the GUI writes the file again with the line unchanged.
    useRobotStore.getState().setRobot({ mass: "64 kg" });
    await writeCodeFileNow(setupFile());
    const written = disk.get(path)!;
    expect(written).toContain(massCall(lang, 64));
    expect(written).toContain(LIVE_PID[lang]);
    expect(writtenFile(key, "setup")?.text).toBe(written);

    // the team edits another value by hand.
    edit(path, massCall(lang, 64), massCall(lang, 65.5));
    const edited = disk.get(path)!;
    const second = await readBackSetupFile();
    expect(second, typeof second === "object" ? second?.message : "").toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("65.5 kg");
    expect(kept()).toEqual([LIVE_PID[lang]]);
    expect(disk.get(path)).toBe(edited);
    expect(edited).toContain(LIVE_PID[lang]);
    expect(writtenFile(key, "setup")?.text).toBe(edited);

    // the next GUI write still holds the line.
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.2 });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(LIVE_PID[lang]);
    expect(disk.get(path)).toContain(massCall(lang, 65.5));
  });

  it("keeps the team's units through read-back, a GUI write and a hand edit", async () => {
    const inches = (value: number) => lang === "java" ? `Inches.of(${value})` : lang === "python" ? `units.inchesToMeters(${value})` : `${value}_in`;
    const pounds = (value: number) => lang === "java" ? `Pounds.of(${value})` : lang === "python" ? `units.lbsToKilograms(${value})` : `${value}_lb`;
    const frame = (width: number, length: number) => `${lang === "java" ? ".withFrame" : ".with_frame"}(${inches(width)}, ${inches(length)})`;
    const mass = (value: number) => `${lang === "java" ? ".withMass" : ".with_mass"}(${pounds(value)})`;
    const key = trackingKey("/robot", lang, path);
    edit(path, /\.with_?[mM]ass\([^)]*\)/, mass(120));
    edit(path, /\.with_?[fF]rame\([^)]*\)/, frame(28, 26));
    if (lang === "java") edit(path, "import com.tempo.config.TempoConfig;", "import com.tempo.config.TempoConfig;\nimport static edu.wpi.first.units.Units.Inches;\nimport static edu.wpi.first.units.Units.Pounds;");
    if (lang === "python") edit(path, "from tempo import (", "from wpimath import units\nfrom tempo import (");
    if (lang === "cpp") edit(path, "#include <tempo/TempoConfig.h>", "#include <units/length.h>\n#include <units/mass.h>\n#include <tempo/TempoConfig.h>");
    const adopted = disk.get(path)!;
    const first = await readBackSetupFile();
    expect(first, typeof first === "object" ? first?.message : "").toMatchObject({ state: "imported" });
    expect(disk.get(path)).toBe(adopted);
    expect(Number.parseFloat(robot().mass)).toBeCloseTo(54.431, 3);

    // a change somewhere else leaves both lines as the team wrote them.
    useRobotStore.getState().setRobot({ slip: "75" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(mass(120));
    expect(disk.get(path)).toContain(frame(28, 26));

    // one value of the frame changes in the GUI: it keeps its unit and the other its text.
    useRobotStore.getState().setRobot((config) => ({ ...config, drivetrain: { ...config.drivetrain, width: "30 in" } }));
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(frame(30, 26));
    expect(disk.get(path)).toContain(mass(120));

    // the team edits the other value by hand, and the mass in the GUI after that.
    edit(path, frame(30, 26), frame(30, 27));
    const second = await readBackSetupFile();
    expect(second, typeof second === "object" ? second?.message : "").toMatchObject({ state: "imported" });
    expect(Number.parseFloat(robot().drivetrain.length)).toBeCloseTo(0.686, 3);
    useRobotStore.getState().setRobot({ mass: "125 lb" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(mass(125));
    expect(disk.get(path)).toContain(frame(30, 27));
    expect(writtenFile(key, "setup")?.text).toBe(disk.get(path));
    // a write with nothing changed leaves the file as it is.
    const settled = disk.get(path)!;
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(settled);
  });

  it("keeps a new spelling of the same value without reporting a change", async () => {
    const plain = lang === "java" ? ".withMass(62)" : ".with_mass(62)";
    const respelled = lang === "java" ? ".withMass(62.0)" : ".with_mass(62.0)";
    edit(path, plain, respelled);
    const result = await readBackSetupFile();
    expect(typeof result === "object" ? result?.message : "").toMatch(/matches Tempo/);
    expect(robot().mass).toBe("62 kg");
    useRobotStore.getState().setRobot({ slip: "75" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toContain(respelled);
  });

  it("leaves an edit it cannot read exactly as it is, asks, and does not write until a version is chosen", async () => {
    addSecondChain();
    const edited = disk.get(path)!;
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "blocked" });
    expect(status()!.message).toMatch(UNREADABLE);
    expect(robot().mass).toBe("62 kg");
    await expect(writeRobotProject([setupFile()])).rejects.toBeInstanceOf(ExternalEditsError);
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(UNREADABLE);
    await setLiveUpdate("setup", true).catch(() => undefined);
    useRobotStore.getState().setRobot({ obstacleMarginM: 0.3 });
    await updateFile("setup").catch(() => undefined);
    expect(disk.get(path)).toBe(edited);
    expect(backups).toEqual([]);
    const shown = await card();
    expect(shown).toMatchObject({ needs: true, chip: { text: "Needs you" } });
    expect(shown.card!.lines.map((line) => line.text).join(" ")).toMatch(UNREADABLE);
    expect(shown.card!.actions.map((action) => action.label)).toEqual(["Use Tempo's version", "Keep my code"]);
  });

  it("asks when a statement changes the config after its chain, or other code in the file changed", async () => {
    const original = disk.get(path)!;
    const later = lang === "java" ? "\n    static { CONFIG.withMass(70); }" : lang === "python" ? "\nCONFIG.with_mass(70)" : "\ninline const auto kHeavier = kConfig;";
    const other = lang === "java" ? "static int extra = 1;\n    " : lang === "python" ? "extra = 1\n" : "inline int extra = 1;\n";
    const end = lang === "python" ? /\)\)\n$/ : lang === "java" ? /;\n\}\n$/ : /;\n\}\n$/;
    for (const change of [
      () => edit(path, end, (found) => lang === "python" ? `))${later}\n` : `;${later}${found.slice(1)}`),
      () => edit(path, DECLARATION[lang], `${other}${DECLARATION[lang]}`),
    ]) {
      disk.set(path, original);
      change();
      await checkReadBack(["config"]);
      expect(status()).toMatchObject({ state: "blocked" });
      expect(status()!.message).toMatch(/Only the robot config/);
      expect(disk.get(path)).not.toBe(original);
      await expect(writeRobotProject([setupFile()])).rejects.toBeInstanceOf(ExternalEditsError);
    }
  });

  it("Keep my code takes the file away from the config: the file stays as edited, and the config is shown to copy", async () => {
    addSecondChain();
    const edited = disk.get(path)!;
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "blocked" });
    expect((await card()).card!.actions.map((action) => action.id)).toContain("keep-code");
    await removeHome("setup");
    expect(useSettingsStore.getState().robotCode[lang].homes.setup).toBeUndefined();
    expect(workspaceRobotFiles().files.map((file) => file.id)).not.toContain("setup");
    expect(writtenFile(trackingKey("/robot", lang, path), "setup")).toBeUndefined();
    expect(status() ?? null).toBeNull();
    const shown = await card();
    expect(shown).toMatchObject({ name: "Robot config", copyOnly: true, needs: false, chip: { text: "No file" } });
    expect(shown.card!.actions.map((action) => action.label)).toEqual(["Create a file…", "Add to a file…"]);
    // nothing writes or reads the file from here: a change in Robot shows in the code to copy only.
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await updateFile("setup", true).catch(() => undefined);
    await checkReadBack(["config"]);
    expect(status() ?? null).toBeNull();
    expect(disk.get(path)).toBe(edited);
    expect(robot().mass).toBe("70 kg");
    expect((await card()).after).toContain(massCall(lang, 70));
    expect(useCodeActivity.getState().entries[0]).toMatchObject({ title: `Stopped writing ${path.split("/").at(-1)}` });
  });

  it("Use Tempo's version replaces the file only after its text is kept as a backup", async () => {
    addSecondChain();
    const edited = disk.get(path)!;
    await checkReadBack(["config"]);
    await writeCodeFileNow(setupFile(), { overwrite: path });
    expect(backups).toEqual([{ path, contents: edited }]);
    expect(disk.get(path)).toBe(setupFile().text);
    await checkReadBack(["config"]);
    expect(status() ?? null).toBeNull();
    expect(useCodeActivity.getState().entries[0]).toMatchObject({ actions: ["restore-backup"] });
  });

  it("asks when Robot and the file both changed, naming what differs, and keeps both until a version is picked", async () => {
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    edit(path, massCall(lang, 62), massCall(lang, 75));
    const edited = disk.get(path)!;
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "conflict", versions: true });
    expect(status()!.message).toContain("Robot mass 70 kg → 75 kg");
    expect(robot().mass).toBe("70 kg");
    await expect(writeCodeFileNow(setupFile())).rejects.toThrow(/changed in both/);
    expect(disk.get(path)).toBe(edited);
    const shown = await card();
    expect(shown.needs).toBe(true);
    expect(shown.card!.title).toBe("The robot config changed in this file and in Tempo");
    expect(shown.card!.actions.map((action) => action.label)).toEqual(["Use the file's version", "Use Tempo's version", "Always use my code", "Keep my code"]);
  });

  it("reads a setup file already in a project it has not written to, when the project is connected", async () => {
    const existing = disk.get(path)!.replace(massCall(lang, 62), massCall(lang, 51));
    localStorage.clear();
    disk.set(path, existing);
    await expect(writeRobotProject([setupFile()])).rejects.toBeInstanceOf(ExternalEditsError);
    await checkReadBack(["config"]);
    expect(status()).toMatchObject({ state: "imported" });
    expect(robot().mass).toBe("51 kg");
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(existing);
  });
});
