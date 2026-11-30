// "Add autos to the chooser" in the robot project: on, each auto registers by
// its name as before; off, each auto is written unnamed, held by the field or
// member robot code reads, and read back the same way.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { readBackAutosFile, useReadBackStore } from "./readBack";
import { writeRobotProject } from "./projectSync";
import { robotProjectFiles } from "./projectFiles";
import { autosRegister, chooserOptional, normalizeDestinations, type CodeHome } from "./destinations";
import { setChooser } from "./destinationEdits";
import { placement } from "./where";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { autosFileCode } from "../sync/syncPayload";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useProjectStore } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { insertedDestinations } from "../../test/destinations";

type Lang = "java" | "python" | "cpp";
const disk = new Map<string, string>();
const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
  if (command === "list_code_files") return [...disk.keys()];
  if (command === "read_code_file") {
    if (!disk.has(args.path)) throw new Error("missing");
    return disk.get(args.path);
  }
  if (command === "create_code_file" || command === "write_code_file") {
    if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
    disk.set(args.path, args.contents);
    return { changed: true, backupPath: null };
  }
  return undefined;
});

const autosFile = (lang: Lang) => placement("autos", lang, useSettingsStore.getState().robotCode[lang])!.path;

async function writeAutos(lang: Lang) {
  const settings = useSettingsStore.getState();
  const robot = useRobotStore.getState().config;
  const files = robotProjectFiles(robot, lang, "2026", settings.robotCode[lang], autosFileCode(lang), [], defaultPathLimits(settings, robot));
  await writeRobotProject(files.filter((file) => file.id === "autos"));
}

/** A whole autos file that declares the class Autos. */
const AUTOS_FILE: Record<Lang, CodeHome> = {
  java: { path: "frc/robot/Autos.java", kind: "file", scope: "frc.robot" },
  python: { path: "autos.py", kind: "file" },
  cpp: { path: "Autos.h", kind: "file" },
};

/** Homes the autos of `lang` as a block in RobotContainer, or with `autosFile` in a whole file of their own. */
function destinations(lang: Lang, { autosFile, chooser }: { autosFile?: true; chooser?: false } = {}) {
  const settings = useSettingsStore.getState();
  const inserted = insertedDestinations()[lang];
  settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: {
    homes: autosFile ? { ...inserted.homes, autos: AUTOS_FILE[lang] } : inserted.homes, ...(chooser === false ? { chooser: false as const } : {}) } } });
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useReadBackStore.setState({ status: {} });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

/** the auto's Setlist as each binding writes it: by name, which registers, or unnamed, which does not. */
const NAMED: Record<Lang, string> = { java: "depotSweep = Setlist.named(\"Depot Sweep\")", python: "depot_sweep = (Setlist.named(\"Depot Sweep\")", cpp: "auto depotSweep = tempo::Setlist::named(\"Depot Sweep\");" };
const UNNAMED: Record<Lang, string> = { java: "depotSweep = new Setlist()", python: "depot_sweep = (Setlist()", cpp: "auto depotSweep = tempo::Setlist();" };
/** what holds the auto for robot code in a generated Autos class. */
const HELD: Record<Lang, RegExp> = {
  java: /public final Setlist depotSweep;[\s\S]*this\.depotSweep = depotSweep;/,
  python: /self\.depot_sweep = depot_sweep/,
  cpp: /return std::make_tuple\(.*std::move\(depotSweep\)\);/,
};

describe.each(["java", "python", "cpp"] as const)("%s autos chooser", (lang) => {
  it("registers each auto by its name by default, and stores nothing for it", async () => {
    destinations(lang, { autosFile: true });
    await writeAutos(lang);
    expect(disk.get(autosFile(lang))).toContain(NAMED[lang]);
    expect(useSettingsStore.getState().robotCode[lang]).not.toHaveProperty("chooser");
  });

  it("writes each auto unnamed in an Autos class with the chooser off, kept as a member robot code reads", async () => {
    destinations(lang, { autosFile: true });
    setChooser(false);
    expect(useSettingsStore.getState().robotCode[lang].chooser).toBe(false);
    await writeAutos(lang);
    const text = disk.get(autosFile(lang))!;
    expect(text).toContain(UNNAMED[lang]);
    expect(text).not.toMatch(/Setlist\s*(?:\.|::)\s*named\(/);
    expect(text).toMatch(HELD[lang]);
    setChooser(true);
    expect(useSettingsStore.getState().robotCode[lang]).not.toHaveProperty("chooser");
    expect(await readBackAutosFile()).toBeNull();
    await writeAutos(lang);
    expect(disk.get(autosFile(lang))).toContain(NAMED[lang]);
  });

  it("reads back an auto edited in the file while it is written unnamed", async () => {
    destinations(lang, { autosFile: true });
    setChooser(false);
    await writeAutos(lang);
    const text = disk.get(autosFile(lang))!;
    const run = lang === "python" ? "depot_run" : "depotRun";
    const sweep = lang === "python" ? "depot_sweep" : "depotSweep";
    const step = lang === "java" ? ".wait(Seconds.of(1.5))" : lang === "python" ? ".wait(1.5)" : ".wait(units::second_t{1.5})";
    const drive = lang === "cpp" ? `${sweep}.drive(${run});` : `.drive(${run})`;
    expect(text).toContain(drive);
    disk.set(autosFile(lang), text.replace(drive, lang === "cpp" ? `${drive}\n        ${sweep}${step};` : `${drive}\n            ${step}`));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id].root.children.map((child) => child.kind)).toEqual(["composer", "wait"]);
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id].name).toBe("Depot Sweep");
  });
});

describe("where the chooser can be left out", () => {
  it("writes Java autos in RobotContainer as unnamed fields with the chooser off", async () => {
    destinations("java");
    setChooser(false);
    expect(autosFileCode("java").body).toContain("Setlist depotSweep = new Setlist()");
  });

  it("keeps Python and C++ autos in a constructor registered, since only the chooser outlives the constructor", () => {
    for (const lang of ["python", "cpp"] as const) {
      destinations(lang, { chooser: false });
      expect(chooserOptional(useSettingsStore.getState().robotCode[lang], lang)).toBe(false);
      expect(autosRegister(useSettingsStore.getState().robotCode[lang], lang)).toBe(true);
      expect(autosFileCode(lang).body).toContain(NAMED[lang]);
    }
  });

  it("keeps a stored chooser off through normalization and drops anything else", () => {
    const stored = normalizeDestinations({ java: { chooser: false }, python: { chooser: true }, cpp: { chooser: "no" } });
    expect(stored.java.chooser).toBe(false);
    expect(stored.python).not.toHaveProperty("chooser");
    expect(stored.cpp).not.toHaveProperty("chooser");
  });
});

describe("unnamed Setlists in read-back", () => {
  it("never takes an intermediate for an auto whose name spells its symbol", async () => {
    destinations("java", { autosFile: true });
    setChooser(false);
    const projects = useProjectStore.getState();
    useProjectStore.setState({ autos: { ...projects.autos,
      grouped: { ...structuredClone(DEPOT_SWEEP), id: "grouped", name: "Grouped", root: { kind: "group", id: "g-root", type: "sequence", children: [
        { kind: "group", id: "g-par", type: "parallel", children: [
          { kind: "group", id: "g-a", type: "sequence", children: [{ kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 }] },
          { kind: "wait", id: "w3", seconds: 3 }] }] } },
      "sequence-one": { ...structuredClone(DEPOT_SWEEP), id: "sequence-one", name: "Sequence 1" } } });
    await writeAutos("java");
    const text = disk.get(autosFile("java"))!;
    expect(text).toMatch(/Setlist sequence1 = new Setlist\(\)/);
    disk.set(autosFile("java"), text.replace("Seconds.of(2)", "Seconds.of(2.5)"));
    const result = await readBackAutosFile();
    expect(typeof result === "object" && result?.state).not.toBe("imported");
    expect(useProjectStore.getState().autos["sequence-one"].root).toEqual(DEPOT_SWEEP.root);
  });
});

describe("code only in a generated Autos class", () => {
  it("stops the autos file with the step Library lacks named, since the class takes its commands from Library", () => {
    destinations("java", { autosFile: true });
    const sweep = structuredClone(DEPOT_SWEEP);
    sweep.root.children.push({ kind: "command", id: "spin", commandId: "", code: { lang: "java", text: "spinUp" } });
    useProjectStore.setState({ autos: { [sweep.id]: sweep } });
    expect(() => autosFileCode("java")).toThrow("Depot Sweep runs spinUp, which Library doesn't have");
    destinations("java");
    expect(autosFileCode("java").body).toContain(".then(spinUp)");
  });
});

describe("unnamed autos keep the link Tempo wrote them with", () => {
  it("edits the auto written under a symbol even after code names were swapped in Tempo", async () => {
    destinations("java", { autosFile: true });
    setChooser(false);
    const wait = (id: string) => ({ ...structuredClone(DEPOT_SWEEP), id, name: id, codeName: id,
      root: { kind: "group" as const, id: `${id}-root`, type: "sequence" as const, children: [{ kind: "wait" as const, id: `${id}-w`, seconds: 1 }] } });
    useProjectStore.setState({ autos: { alpha: wait("alpha"), beta: wait("beta") } });
    await writeAutos("java");
    const projects = useProjectStore.getState();
    projects.updateAuto("alpha", { codeName: "beta" });
    projects.updateAuto("beta", { codeName: "alpha" });
    const text = disk.get(autosFile("java"))!;
    disk.set(autosFile("java"), text.replace(/(Setlist alpha = new Setlist\(\)\s*\.wait\(Seconds\.of\()1\)/, "$12)"));
    expect(disk.get(autosFile("java"))).not.toBe(text);
    await readBackAutosFile();
    const autos = useProjectStore.getState().autos;
    expect(autos.beta.root.children[0]).toMatchObject({ kind: "wait", seconds: 1 });
    expect(autos.alpha.root.children[0]).not.toMatchObject({ seconds: 1 });
  });

  it("refuses an unnamed Setlist added beside the autos while they register, or one another definition runs", async () => {
    destinations("java", { autosFile: true });
    await writeAutos("java");
    const text = disk.get(autosFile("java"))!;
    const added = text.replace("public Autos(", "public final Setlist extra;\n\n    public Autos(")
      .replace(/(\n\s*this\.depotSweep = depotSweep;)/, "\n        Setlist extra = new Setlist()\n            .wait(Seconds.of(1));$1\n        this.extra = extra;");
    disk.set(autosFile("java"), added);
    const result = await readBackAutosFile();
    expect(result).toMatchObject({ state: "blocked", message: expect.stringMatching(/extra in Tempo; it is part of an auto/) });
    expect(Object.keys(useProjectStore.getState().autos)).toEqual([DEPOT_SWEEP.id]);
  });
});

describe("links of autos gone or renamed in Tempo", () => {
  const wait = (id: string) => ({ ...structuredClone(DEPOT_SWEEP), id, name: id, codeName: id,
    root: { kind: "group" as const, id: `${id}-root`, type: "sequence" as const, children: [{ kind: "wait" as const, id: `${id}-w`, seconds: 1 }] } });
  const editAlpha = () => {
    const text = disk.get(autosFile("java"))!;
    disk.set(autosFile("java"), text.replace(/(Setlist alpha = new Setlist\(\)\s*\.wait\(Seconds\.of\()1\)/, "$12)"));
    expect(disk.get(autosFile("java"))).not.toBe(text);
  };
  beforeEach(() => {
    destinations("java", { autosFile: true });
    setChooser(false);
    useProjectStore.setState({ autos: { alpha: wait("alpha"), beta: wait("beta") } });
  });

  it("never hands a deleted auto's edit to the auto now written under its symbol", async () => {
    await writeAutos("java");
    useProjectStore.setState({ autos: { beta: { ...useProjectStore.getState().autos.beta, codeName: "alpha" } } });
    editAlpha();
    expect(await readBackAutosFile()).toMatchObject({ state: "blocked" });
    expect(useProjectStore.getState().autos.beta.root.children[0]).toMatchObject({ seconds: 1 });
  });

  it("keeps each symbol's link after an import across swapped code names", async () => {
    await writeAutos("java");
    useProjectStore.getState().updateAuto("alpha", { codeName: "beta" });
    useProjectStore.getState().updateAuto("beta", { codeName: "alpha" });
    editAlpha();
    expect(await readBackAutosFile()).toMatchObject({ state: "imported" });
    const text = disk.get(autosFile("java"))!;
    disk.set(autosFile("java"), text.replace(/(Setlist beta = new Setlist\(\)\s*\.wait\(Seconds\.of\()1\)/, "$13)"));
    expect(await readBackAutosFile()).toMatchObject({ state: "imported" });
    expect(useProjectStore.getState().autos.beta.root.children[0]).toMatchObject({ seconds: 3 });
    expect(useProjectStore.getState().autos.alpha.root.children[0]).toMatchObject({ seconds: 2 });
  });
});

describe("Java autos kept as constructor locals", () => {
  it("refuses to write them unnamed, since only the chooser keeps them past the constructor", async () => {
    destinations("java");
    const legacy = [
      "package frc.robot;", "// tempo:begin autos-imports", "import com.tempo.*;", "import com.tempo.wpi.Setlist;", "// tempo:end autos-imports", "",
      "public class RobotContainer {", "  public RobotContainer() {",
      "    // tempo:begin autos", "    Setlist old = Setlist.named(\"Old\");", "    // tempo:end autos",
      "  }", "}", "",
    ].join("\n");
    disk.set(autosFile("java"), legacy);
    setChooser(false);
    await expect(writeAutos("java")).rejects.toThrow("locals of its constructor, which only the auto chooser keeps");
    expect(disk.get(autosFile("java"))).toBe(legacy);
    setChooser(true);
    await writeAutos("java");
    expect(disk.get(autosFile("java"))).toContain("Setlist depotSweep = Setlist.named(\"Depot Sweep\")");
  });
});
