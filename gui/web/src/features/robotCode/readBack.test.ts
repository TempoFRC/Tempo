import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { checkReadBack, readBackAutosFile, restoreRemoved, useReadBackStore } from "./readBack";
import { definitionSources } from "../../code";
import { ExternalEditsError, writeRobotProject } from "./projectSync";
import { trackingKey, writtenFile } from "./writtenFiles";
import { robotProjectFiles } from "./projectFiles";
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

const autosFile = (lang: "java" | "python" | "cpp") =>
  placement("autos", lang, useSettingsStore.getState().robotCode[lang])!.path;

type Lang = "java" | "python" | "cpp";
/** Homes the autos of `lang` in a whole file that declares the class TeamAutos in `autos`, below the package or folder `base`. */
function autosInTeamFile(lang: Lang, base = "") {
  const settings = useSettingsStore.getState();
  const folder = base ? `${base}/autos` : "autos";
  const path = `${folder}/${lang === "java" ? "TeamAutos.java" : lang === "python" ? "team_autos.py" : "TeamAutos.h"}`;
  settings.update({ defaultLang: lang, robotCode: { ...settings.robotCode, [lang]: { homes: { ...settings.robotCode[lang].homes,
    autos: { path, kind: "file", ...(lang === "python" ? {} : { scope: folder.replaceAll("/", ".") }) } } } } });
}

async function writeAutos(lang: "java" | "python" | "cpp") {
  const settings = useSettingsStore.getState();
  const robot = useRobotStore.getState().config;
  const files = robotProjectFiles(robot, lang, "2026", settings.robotCode[lang], autosFileCode(lang), [], defaultPathLimits(settings, robot));
  await writeRobotProject(files.filter((file) => file.id === "autos"));
}

beforeEach(() => {
  localStorage.clear(); disk.clear(); bridge.mockClear();
  vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
  setWorkspaceActivity("workspace");
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useReadBackStore.setState({ status: {} });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
});
afterEach(() => { vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

describe.each(["java", "python", "cpp"] as const)("%s autos class read-back", (lang) => {
  beforeEach(() => {
    autosInTeamFile(lang, "team");
  });

  it("imports a path edited in the file and lets Write proceed", async () => {
    await writeAutos(lang);
    const path = autosFile(lang);
    expect(await readBackAutosFile()).toBeNull();
    const edited = disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05");
    expect(edited).not.toBe(disk.get(path));
    disk.set(path, edited);
    const status = await readBackAutosFile();
    expect(status, `${typeof status === "object" ? status?.message : ""}\n${edited}`).toMatchObject({ state: "imported" });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
    expect(writtenFile(trackingKey("/robot", lang, path), "autos")?.text).toBe(edited);
    expect(await readBackAutosFile()).toBeNull();
    await writeAutos(lang);
    expect(disk.get(path)).toContain("4.9, 5.05");
  });

  it("keeps the file and the editor apart when the path has unsaved editor changes", async () => {
    await writeAutos(lang);
    const path = autosFile(lang);
    useEditorStore.getState().loadProject(DEPOT_RUN);
    useEditorStore.getState().setOpenPath(DEPOT_RUN.id);
    useEditorStore.setState({ dirty: true });
    disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("unsaved changes") });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
    await expect(writeAutos(lang)).rejects.toThrow("changed outside Tempo");
  });

  it("reports a conflict when the path changed in both Tempo and the file", async () => {
    await writeAutos(lang);
    const path = autosFile(lang);
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("changed in both") });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
  });

  it("leaves edits outside the definitions to the team", async () => {
    await writeAutos(lang);
    const path = autosFile(lang);
    const comment = lang === "python" ? "\n# team note\nTEAM_VALUE = 3\n" : "\n// team note\nint teamValue = 3;\n";
    disk.set(path, disk.get(path)! + comment);
    expect(await readBackAutosFile()).toMatchObject({ state: "blocked" });
    await expect(writeAutos(lang)).rejects.toThrow("changed outside Tempo");
  });
});

it("imports an auto edited in the file", async () => {
  autosInTeamFile("java");
  await writeAutos("java");
  const path = autosFile("java");
  disk.set(path, disk.get(path)!.replace(".drive(depotRun);", ".drive(depotRun)\n            .wait(Seconds.of(1.5));"));
  { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
  const children = useProjectStore.getState().autos[DEPOT_SWEEP.id].root.children;
  expect(children.map((child) => child.kind)).toEqual(["composer", "wait"]);
});

it("clears a conflict once the file is reverted", async () => {
  autosInTeamFile("java");
  await writeAutos("java");
  const path = autosFile("java"), original = disk.get(path)!;
  disk.set(path, original + "\n// team note\nint teamValue = 3;\n");
  await checkReadBack();
  expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "blocked" });
  disk.set(path, original);
  await checkReadBack();
  expect(useReadBackStore.getState().status.autos ?? null).toBeNull();
});

it("reads an unchanged edited file without planning again or reporting again", async () => {
  autosInTeamFile("java");
  await writeAutos("java");
  const path = autosFile("java");
  disk.set(path, disk.get(path)! + "\nint teamValue = 3;\n");
  await checkReadBack();
  const reported = useReadBackStore.getState().status.autos;
  const generated = vi.spyOn(await import("../sync/syncPayload"), "autosFileCode");
  const renders = vi.fn();
  const unsubscribe = useReadBackStore.subscribe(renders);
  await checkReadBack();
  await checkReadBack();
  unsubscribe();
  expect(generated).not.toHaveBeenCalled();
  expect(renders).not.toHaveBeenCalled();
  expect(useReadBackStore.getState().status.autos).toBe(reported);
});

it("measures a later edit against what Tempo generates after a non-canonical import", async () => {
  autosInTeamFile("python");
  await writeAutos("python");
  const path = autosFile("python");
  disk.set(path, disk.get(path)!.replace("4.7, 5.05, -0.7", "1.50, 5.05, math.radians(90)"));
  { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2]).toMatchObject({ x: 1.5, heading: { fixedRad: 1.5708 } });
  disk.set(path, disk.get(path)!.replace("1.50, 5.05", "1.50, 5.25"));
  { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].y).toBe(5.25);
});

const javaAutos = async () => {
  autosInTeamFile("java");
  await writeAutos("java");
  return autosFile("java");
};

it("keeps an unwritten Tempo change through a formatting-only edit and reports the later edit as a conflict", async () => {
  const path = await javaAutos();
  // a Tempo change that is not written yet: the second waypoint moves to x 3.
  const moved = structuredClone(DEPOT_RUN);
  moved.waypoints[1] = { ...moved.waypoints[1], x: 3 };
  useProjectStore.getState().updatePath(DEPOT_RUN.id, { waypoints: moved.waypoints });
  disk.set(path, disk.get(path)!.replace("public final class TeamAutos {", "public final class TeamAutos  {\n"));
  expect(await readBackAutosFile()).toBeNull();
  disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
  expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("changed in both") });
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[1].x).toBe(3);
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
});

it("says the file matches Tempo only when nothing changed in Tempo", async () => {
  const path = await javaAutos();
  disk.set(path, disk.get(path)!.replace("public final class TeamAutos {", "public final class TeamAutos  {\n"));
  expect(await readBackAutosFile()).toMatchObject({ state: "imported", message: expect.stringContaining("matches Tempo") });
});

it("imports after the Angle unit changes, and Write then proceeds", async () => {
  const path = await javaAutos();
  useSettingsStore.getState().update({ angularUnit: "deg" });
  disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
  { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
  await writeAutos("java");
  expect(disk.get(path)).toContain("Rotation2d.fromDegrees(");
  expect(disk.get(path)).toContain("4.9, 5.05");
});

it("imports after the WPILib year changes", async () => {
  const path = await javaAutos();
  useSettingsStore.getState().update({ wpilibYear: "2027" });
  disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
  { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
});

it("keeps a shown conflict when the workspace moves during a check", async () => {
  const path = await javaAutos();
  useReadBackStore.setState({ status: { autos: { state: "conflict", message: "shown", file: "autos/TeamAutos.java" } } });
  disk.set(path, disk.get(path)!.replace("4.7, 5.05", "4.9, 5.05"));
  const original = bridge.getMockImplementation()!;
  let reads = 0;
  bridge.mockImplementation(async (command, args) => {
    // the re-read after planning finds the workspace moved on.
    if (command === "read_code_file" && args.path === path && ++reads === 2) useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxA: 2.9 });
    return original(command, args);
  });
  try { await checkReadBack(); } finally { bridge.mockImplementation(original); }
  expect(reads).toBe(2);
  expect(useReadBackStore.getState().status.autos).toMatchObject({ state: "conflict", message: "shown" });
  expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
});

/** a copy of the definition `symbol` as `copy`, placed on the lines after it. */
function duplicate(text: string, lang: "java" | "python" | "cpp", symbol: string, copy: string): string {
  const range = definitionSources(text, lang).get(symbol)!;
  const lineStart = text.lastIndexOf("\n", range.start - 1) + 1;
  const indent = text.slice(lineStart, range.start);
  const statement = range.text.replace(new RegExp(`\\b${symbol}\\b`, "g"), copy);
  return `${text.slice(0, range.end)}\n${indent}${statement}${text.slice(range.end)}`;
}

/** the file without the definition `symbol`. */
function remove(text: string, lang: "java" | "python" | "cpp", symbol: string): string {
  const range = definitionSources(text, lang).get(symbol)!;
  const lineStart = text.lastIndexOf("\n", range.start - 1) + 1;
  return text.slice(0, lineStart) + text.slice(range.end).replace(/^[^\n]*\n/, "");
}

describe.each(["java", "python", "cpp"] as const)("%s definitions added, removed and renamed in the file", (lang) => {
  const name = (camel: string) => lang === "python" ? camel.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`) : camel;
  const run = name("depotRun"), sweep = name("depotSweep");
  beforeEach(async () => {
    autosInTeamFile(lang, "team");
    await writeAutos(lang);
  });
  const path = () => autosFile(lang);
  const pathNamed = (codeName: string) => Object.values(useProjectStore.getState().paths).find((entry) => entry.codeName === codeName);

  it("adds a path defined in the file", async () => {
    const extra = name("extraRun");
    disk.set(path(), duplicate(disk.get(path())!, lang, run, extra).replace(/(\n[^\n]*extra[^\n]*[\s\S]*?)4\.7, 5\.05/, "$14.1, 5.05"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    const added = pathNamed(extra)!;
    expect(added).toBeDefined();
    expect(added.waypoints.at(-1)!.x).toBe(4.1);
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.7);
    await writeAutos(lang);
    expect(disk.get(path())).toContain(`${extra} =`);
  });

  it("names a path added in the file through Composer.named(...)", async () => {
    const extra = name("extraRun");
    const start = lang === "cpp" ? "::start_at(" : lang === "python" ? ".start_at(" : ".startAt(";
    const added = duplicate(disk.get(path())!, lang, run, extra);
    const at = added.indexOf(start, added.search(new RegExp(`\\b${extra}\\b`)));
    const separator = lang === "cpp" ? "::" : ".";
    disk.set(path(), `${added.slice(0, at)}${separator}named("Center route")\n      .${added.slice(at + separator.length)}`);
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(pathNamed(extra)).toMatchObject({ name: "Center route", codeName: extra });
  });

  it("follows a path renamed in Tempo since the write when the file edits it", async () => {
    useProjectStore.getState().renamePath(DEPOT_RUN.id, "Depot Run Two");
    disk.set(path(), disk.get(path())!.replace("4.7, 5.05", "4.9, 5.05"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toMatchObject({ name: "Depot Run Two" });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].codeName).toBeUndefined();
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[2].x).toBe(4.9);
  });

  it("reads back a waypoint bias edited in the file", async () => {
    const waypoints = structuredClone(DEPOT_RUN.waypoints);
    waypoints[1] = { ...waypoints[1], bias: { dirRad: 0, reachM: 0.8 } };
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { waypoints });
    await writeAutos(lang);
    const text = disk.get(path())!;
    expect(text).toMatch(/Bias/);
    disk.set(path(), text.replace(/(Bias[^\n]*?)0\.8(?!\d)/, "$11.2"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[1].bias).toEqual({ dirRad: 0, reachM: 1.2 });
  });

  it("reads back a start bias edited in the file", async () => {
    const waypoints = structuredClone(DEPOT_RUN.waypoints);
    waypoints[0] = { ...waypoints[0], bias: { dirRad: 0, reachM: 0.8 } };
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { waypoints });
    await writeAutos(lang);
    const text = disk.get(path())!;
    expect(text).toMatch(/start_?[Aa]t\(.*Bias/);
    disk.set(path(), text.replace(/(Bias[^\n]*?)0\.8(?!\d)/, "$11.2"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].waypoints[0].bias).toEqual({ dirRad: 0, reachM: 1.2 });
  });

  it("reads back a wait added to an auto in the Setlist vocabulary", async () => {
    const step = lang === "java" ? ".wait(Seconds.of(1.5))" : lang === "python" ? ".wait(1.5)" : ".wait(units::second_t{1.5})";
    const text = disk.get(path())!;
    const drive = lang === "cpp" ? `${sweep}.drive(${run});` : `.drive(${run})`;
    expect(text).toContain(drive);
    disk.set(path(), text.replace(drive, lang === "cpp" ? `${drive}\n        ${sweep}${step};` : `${drive}\n            ${step}`));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id].root.children.map((child) => child.kind)).toEqual(["composer", "wait"]);
  });

  it("adds an auto defined in the file", async () => {
    const extra = name("extraSweep");
    disk.set(path(), duplicate(disk.get(path())!, lang, sweep, extra).replace(/(\n[^\n]*extra[^\n]*)"Depot Sweep"/, '$1"Extra Sweep"'));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    const added = Object.values(useProjectStore.getState().autos).find((auto) => auto.name === "Extra Sweep")!;
    expect(added.codeName).toBe(extra);
    expect(added.root.children).toMatchObject([{ kind: "composer", composerId: DEPOT_RUN.id }]);
  });

  it("calls an added definition that takes a code name Tempo uses a conflict", async () => {
    useProjectStore.getState().addProjects([{ ...structuredClone(DEPOT_RUN), id: "tempo-extra", name: "Extra Run", codeName: name("extraRun") }], []);
    disk.set(path(), duplicate(disk.get(path())!, lang, run, name("extraRun")));
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("code name") });
  });

  it("removes an auto removed from the file, and restores it", async () => {
    disk.set(path(), remove(disk.get(path())!, lang, sweep));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported", message: expect.stringContaining("Removed Depot Sweep") }); }
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]).toBeUndefined();
    expect(useReadBackStore.getState().removed?.autos.map((auto) => auto.id)).toEqual([DEPOT_SWEEP.id]);
    restoreRemoved();
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]?.name).toBe("Depot Sweep");
  });

  it("keeps a path an auto still uses, as a conflict", async () => {
    disk.set(path(), remove(disk.get(path())!, lang, run));
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("still uses") });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toBeDefined();
  });

  it("removes a path and the auto that used it together", async () => {
    disk.set(path(), remove(remove(disk.get(path())!, lang, sweep), lang, run));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toBeUndefined();
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]).toBeUndefined();
  });

  it("keeps a removed path Tempo changed, as a conflict", async () => {
    disk.set(path(), remove(remove(disk.get(path())!, lang, sweep), lang, run));
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("changed in Tempo") });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toBeDefined();
  });

  it("renames a path, following the auto that uses it", async () => {
    const renamed = name("mainRun");
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${run}\\b`, "g"), renamed));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].codeName).toBe(renamed);
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id].root.children).toMatchObject([{ kind: "composer", composerId: DEPOT_RUN.id }]);
    await writeAutos(lang);
    expect(disk.get(path())).toContain(`${renamed} =`);
    expect(disk.get(path())).not.toMatch(new RegExp(`\\b${run}\\b`));
  });

  it("keeps a Tempo change not yet written through a rename alone", async () => {
    const renamed = name("mainRun");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${run}\\b`, "g"), renamed));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    const updated = useProjectStore.getState().paths[DEPOT_RUN.id];
    expect(updated.codeName).toBe(renamed);
    expect(updated.maxV).toBe(3.9);
  });

  it("keeps a Tempo change to an auto through renaming its Setlist alone", async () => {
    const renamed = name("mainSweep");
    const root = structuredClone(useProjectStore.getState().autos[DEPOT_SWEEP.id].root);
    root.children.push({ kind: "wait", id: "tempo-wait", seconds: 1 });
    useProjectStore.getState().updateAuto(DEPOT_SWEEP.id, { root });
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${sweep}\\b`, "g"), renamed));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    const updated = useProjectStore.getState().autos[DEPOT_SWEEP.id];
    expect(updated.codeName).toBe(renamed);
    expect(updated.root.children.map((child) => child.kind)).toEqual(["composer", "wait"]);
    expect(Object.keys(useProjectStore.getState().autos)).toEqual([DEPOT_SWEEP.id]);
  });

  it("takes a path renamed and edited at once as one removed and one added", async () => {
    const renamed = name("mainRun");
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${run}\\b`, "g"), renamed).replace("4.7, 5.05", "4.9, 5.05"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toBeUndefined();
    const added = pathNamed(renamed)!;
    expect(added.waypoints[2].x).toBe(4.9);
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id].root.children).toMatchObject([{ kind: "composer", composerId: added.id }]);
    expect(useReadBackStore.getState().removed?.paths.map((entry) => entry.id)).toEqual([DEPOT_RUN.id]);
  });

  it("calls a path renamed and edited at once that Tempo changed a conflict", async () => {
    const renamed = name("mainRun");
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${run}\\b`, "g"), renamed).replace("4.7, 5.05", "4.9, 5.05"));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "conflict" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].maxV).toBe(3.9);
  });

  it("does not pair an unrelated removed and added path", async () => {
    const extra = useProjectStore.getState().newPath("Extra Run");
    useProjectStore.getState().updatePath(extra.id, { waypoints: structuredClone(DEPOT_RUN.waypoints).map((point) => ({ ...point, x: point.x + 1 })) });
    await writeAutos(lang);
    const other = name("otherRun");
    disk.set(path(), remove(duplicate(disk.get(path())!, lang, run, other), lang, name("extraRun")));
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[extra.id]).toBeUndefined();
    expect(useReadBackStore.getState().removed?.paths.map((entry) => entry.name)).toEqual(["Extra Run"]);
    expect(pathNamed(other)!.waypoints[2].x).toBe(4.7);
  });

  it("keeps a used path whose definition was replaced by an unrelated one, as a conflict", async () => {
    disk.set(path(), remove(duplicate(disk.get(path())!, lang, run, name("otherRun")), lang, run).replace("4.7, 5.05", "4.1, 5.05"));
    expect(await readBackAutosFile()).toMatchObject({ state: "conflict", message: expect.stringContaining("still uses") });
    expect(useProjectStore.getState().paths[DEPOT_RUN.id]).toBeDefined();
  });

  it("continues an import that saved its paths but not its autos", async () => {
    const extra = name("extraRun");
    disk.set(path(), duplicate(disk.get(path())!, lang, run, extra));
    useProjectStore.getState().addProjects([{ ...structuredClone(DEPOT_RUN), id: `source-${extra}`, name: extra, codeName: extra }], []);
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(Object.values(useProjectStore.getState().paths).filter((entry) => entry.codeName === extra)).toHaveLength(1);
  });

  it("continues a rename whose path was saved before its autos", async () => {
    const renamed = name("mainRun");
    disk.set(path(), disk.get(path())!.replace(new RegExp(`\\b${run}\\b`, "g"), renamed));
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { codeName: renamed });
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].codeName).toBe(renamed);
  });

  it("takes a file reverted to an older version Tempo wrote", async () => {
    const older = disk.get(path())!;
    useProjectStore.getState().updatePath(DEPOT_RUN.id, { maxV: 3.9 });
    const extra = useProjectStore.getState().newPath("Extra Run");
    useProjectStore.getState().updatePath(extra.id, { waypoints: structuredClone(DEPOT_RUN.waypoints) });
    await writeAutos(lang);
    expect(disk.get(path())).toContain(name("extraRun"));
    disk.set(path(), older);
    { const result = await readBackAutosFile(); expect(result, JSON.stringify(result)).toMatchObject({ state: "imported" }); }
    expect(useProjectStore.getState().paths[extra.id]).toBeUndefined();
    expect(useProjectStore.getState().paths[DEPOT_RUN.id].maxV).toBe(4.5);
    await writeAutos(lang);
    expect(disk.get(path())).toBe(older);
  });
});

it("offers Overwrite for an autos class read-back cannot take", async () => {
  autosInTeamFile("java");
  await writeAutos("java");
  const path = autosFile("java"), original = disk.get(path)!;
  disk.set(path, original + "\n// team note\nint teamValue = 3;\n");
  const files = robotProjectFiles(useRobotStore.getState().config, "java", "2026", useSettingsStore.getState().robotCode.java, autosFileCode("java"), [],
    defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config)).filter((file) => file.id === "autos");
  const refused = await writeRobotProject(files).catch((error: unknown) => error);
  expect(refused).toBeInstanceOf(ExternalEditsError);
  await writeRobotProject(files, { overwrite: (refused as ExternalEditsError).paths });
  expect(disk.get(path)).toBe(original);
});

describe("removed documents", () => {
  const removal = () => ({ file: "TeamAutos.java", paths: [], autos: [structuredClone(DEPOT_SWEEP)] });
  it("are forgotten when the read-back statuses are cleared", () => {
    useReadBackStore.getState().noteRemoved(removal());
    useReadBackStore.getState().clear();
    expect(useReadBackStore.getState().removed).toBeNull();
  });

  it("are forgotten when the workspace is replaced", () => {
    useReadBackStore.getState().noteRemoved(removal());
    useProjectStore.setState((state) => ({ generation: state.generation + 1 }));
    expect(useReadBackStore.getState().removed).toBeNull();
  });

  it("cannot be restored into another workspace", () => {
    useProjectStore.setState({ autos: {} });
    useReadBackStore.getState().noteRemoved(removal());
    setWorkspaceActivity("workspace");
    restoreRemoved();
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]).toBeUndefined();
  });

  it("are not restored while a workspace replacement is in progress", () => {
    useProjectStore.setState({ autos: {} });
    useReadBackStore.getState().noteRemoved(removal());
    useBindingsStore.setState({ replacementPending: true });
    expect(() => restoreRemoved()).toThrow();
    expect(useProjectStore.getState().autos[DEPOT_SWEEP.id]).toBeUndefined();
  });
});
