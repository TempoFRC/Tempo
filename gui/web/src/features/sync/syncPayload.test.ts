import { beforeEach, describe, expect, it } from "vitest";
import { autosFileCode } from "./syncPayload";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { defaultPathLimits } from "../robot/defaultLimits";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import type { SourceLanguage } from "./managedSource";
import { sourceMask } from "../../code/existing";
import { errorText, formatQuantityText, SI_UNITS } from "../../units/measurements";

function path(id = "route", name = "Route"): PathProject {
  return { id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069,
    maxV: 3, maxA: 4, maxC: 5, waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0 } }, { x: 3, y: 2, heading: "any" }] };
}

function auto(id = "auto", name = "Auto"): AutoProject {
  return { id, name, createdAt: 0, updatedAt: 0, root: { kind: "group", type: "sequence", id: `${id}-root`,
    children: [{ kind: "composer", id: `${id}-path`, composerId: "route" }] } };
}

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState({ paths: {}, autos: {} });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  usePackStore.setState(usePackStore.getInitialState(), true);
});

/** the autos code in the robot language. */
const syncAutos = () => autosFileCode(useSettingsStore.getState().defaultLang);
/** the C++ start pose of a path at (2, 3) facing 0, in the year-neutral WPILib spelling. */
const CPP_START = "tempo::wpilib::Pose2d{tempo::wpilib::units::meter_t{2}, tempo::wpilib::units::meter_t{3}, tempo::wpilib::units::radian_t{0}}";

/** a default definition name: snake_case in Python, lowerCamel elsewhere. */
const S = (language: string, camel: string) => language === "python" ? camel.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`) : camel;

describe.each<SourceLanguage>(["java", "python", "cpp"])("%s sync payload", (language) => {
  beforeEach(() => useSettingsStore.setState({ defaultLang: language }));

  it("emits an empty payload for an empty workspace", () => {
    expect(syncAutos()).toEqual({ imports: "", body: "", pathLinks: [] });
  });

  it("exports every path with separate imports and no synthetic auto", () => {
    useProjectStore.setState({ paths: { route: path(), unused: path("unused", "Unused") } });
    const result = syncAutos();
    expect(result.imports).toMatch(language === "cpp" ? /^#include / : language === "python" ? /^from tempo import / : /^import /);
    expect(result.body).toContain("route =");
    expect(result.body).toContain("unused =");
    expect(result.pathLinks).toEqual([{ id: "route", symbol: "route" }, { id: "unused", symbol: "unused" }]);
    expect(sourceMask(result.body, language).lineComments).toHaveLength(0);
    expect(result.body).not.toContain("Tempo source sync");
    expect(result.body).not.toContain("tempoSourceSync");
    expect(result.body).not.toMatch(/\bSetlist\s*(?:\(|(?:\.|::)\s*named\s*\()/);
    expect(result.body).not.toMatch(/^(?:import |from .* import|#include )/m);
  });

  it("shares one path definition across multiple autos", () => {
    useProjectStore.setState({ paths: { route: path() }, autos: { first: auto("first", "First"), second: auto("second", "Second") } });
    const result = syncAutos();
    expect(result.body.match(/\broute =/g)).toHaveLength(1);
    expect(result.pathLinks).toEqual([{ id: "route", symbol: "route" }]);
    expect(result.body.match(/\bfirst =/g)).toHaveLength(1);
    expect(result.body.match(/\bsecond =/g)).toHaveLength(1);
    expect(result.body.indexOf("route =")).toBeLessThan(result.body.indexOf("first ="));
    expect(result.body.indexOf("route =")).toBeLessThan(result.body.indexOf("second ="));
    expect(sourceMask(result.body, language).lineComments).toHaveLength(0);
    expect(result.body).not.toContain("Tempo source sync");
    expect(result.body).not.toContain("tempoSyncRoot");
  });

  it("preserves comment markers inside authored auto names", () => {
    const name = 'Auto // # "quoted"';
    useProjectStore.setState({ paths: { route: path("route", "Route // #") }, autos: { auto: auto("auto", name) } });
    const { body } = syncAutos();
    expect(body).toContain(JSON.stringify(name));
    expect(sourceMask(body, language).lineComments).toHaveLength(0);
    expect(body).not.toMatch(/Composer: |Setlist: |tempo:begin|tempo:end/);
  });

  it("allocates shared names consistently when display names collide", () => {
    useProjectStore.setState({ paths: { route: path(), other: path("other") }, autos: { auto: auto("auto", "Route") } });
    const result = syncAutos();
    expect(result.body).toContain("route_2 =");
    expect(result.body).toContain("route_3 =");
    expect(result.body).toContain(".drive(route)");
    expect(result.pathLinks).toEqual([{ id: "route", symbol: "route" }, { id: "other", symbol: "route_2" }]);
  });

  it("records verbatim multiword and explicit IR symbols in every language", () => {
    useProjectStore.setState({ paths: { route: path("route", "Red path"), other: { ...path("other"), codeName: "CarryRoute" } } });
    const result = syncAutos();
    expect(result.pathLinks).toEqual([{ id: "route", symbol: S(language, "redPath") }, { id: "other", symbol: "CarryRoute" }]);
    expect(result.body).toContain(`${S(language, "redPath")} =`);
    expect(result.body).toContain("CarryRoute =");
    expect(result.body).not.toContain(language === "python" ? "redPath =" : "red_path =");
  });

  it("refuses a Setlist with no steps, naming it once however many autos run it", () => {
    const blank: AutoProject = { ...auto("blank", "Blank"), root: { kind: "group", type: "sequence", id: "blank-root", children: [] } };
    const outer: AutoProject = { ...auto("outer", "Outer"), root: { kind: "group", type: "sequence", id: "outer-root", children: [
      { kind: "composer", id: "outer-path", composerId: "route" }, { kind: "setlist", id: "outer-blank", setlistId: "blank" },
    ] } };
    useProjectStore.setState({ paths: { route: path() }, autos: { blank, outer } });
    expect(() => syncAutos()).toThrow(/^Blank: This auto has no steps\. Add a step before exporting\.$/);
    // an empty "Sequence" group run alongside other steps is written as a Setlist of its own.
    const together: AutoProject = { ...auto("together", "Together"), root: { kind: "group", type: "sequence", id: "together-root", children: [
      { kind: "group", type: "parallel", id: "both", children: [
        { kind: "composer", id: "both-path", composerId: "route" }, { kind: "group", type: "sequence", id: "both-empty", children: [] },
      ] },
    ] } };
    useProjectStore.setState({ autos: { together } });
    expect(() => syncAutos()).toThrow(/^Together: 'Sequence' has no steps\. Add a step to the group, or remove the group\.$/);
  });

  it("lists a problem once when several autos reach it", () => {
    const inner: AutoProject = { ...auto("inner", "Inner"), root: { kind: "group", type: "sequence", id: "inner-root", children: [
      { kind: "composer", id: "inner-path", composerId: "gone" },
    ] } };
    const outer: AutoProject = { ...auto("outer", "Outer"), root: { kind: "group", type: "sequence", id: "outer-root", children: [
      { kind: "setlist", id: "outer-inner", setlistId: "inner" },
    ] } };
    const again: AutoProject = { ...outer, id: "again", name: "Again" };
    useProjectStore.setState({ paths: { route: path() }, autos: { inner, outer, again } });
    expect(() => syncAutos()).toThrow(
      /^Inner: This step points to a path that no longer exists or has no waypoints\. Pick a different path or delete the step\.$/);
  });

  it("refuses an auto whose paths flip differently between alliances, and writes autos of either frame side by side", () => {
    const neutral: PathProject = { ...path("neutral", "Neutral"), origin: "neutral", waypoints: [
      { x: 3, y: 2, heading: { fixedRad: 0 } }, { x: 5, y: 2, heading: "any" },
    ] };
    const drives = (id: string, name: string, ...composerIds: string[]): AutoProject => ({ ...auto(id, name), root: {
      kind: "group", type: "sequence", id: `${id}-root`, children: composerIds.map((composerId) => ({ kind: "composer", id: `${id}-${composerId}`, composerId })) } });
    useProjectStore.setState({ paths: { route: path(), neutral }, autos: { blue: drives("blue", "Blue", "route"), center: drives("center", "Center", "neutral") } });
    const body = syncAutos().body;
    expect(body).toMatch(/\bblue =/);
    expect(body).toMatch(/\bcenter =/);
    useProjectStore.setState({ autos: { blue: drives("blue", "Blue", "route"), mixed: drives("mixed", "Mixed", "route", "neutral") } });
    expect(() => syncAutos()).toThrow(/^Mixed: Neutral paths cannot join alliance-flipped paths/);
  });

  it("refuses a Drive to target off the field, as the binding refuses it as the autos class is built", () => {
    const to = (x: number): AutoProject => ({ ...auto("to", "Far"), root: { kind: "group", type: "sequence", id: "to-root", children: [
      { kind: "composer", id: "to-path", composerId: "route" }, { kind: "to", id: "to-target", x, y: 3 },
    ] } });
    useProjectStore.setState({ paths: { route: path() }, autos: { to: to(5) } });
    expect(syncAutos().body).toMatch(/\.to\(5, 3\)/);
    useProjectStore.setState({ autos: { to: to(20) } });
    let refusal: unknown;
    try { syncAutos(); } catch (error) { refusal = error; }
    expect(formatQuantityText(errorText(refusal), SI_UNITS)).toMatch(/^Far: This drive's target .*off the field/);
  });

  it("leaves a path with no waypoints out, and names it when an auto drives it", () => {
    const blank: PathProject = { ...path("blank", "Not started"), waypoints: [] };
    useProjectStore.setState({ paths: { route: path(), blank }, autos: { auto: auto() } });
    const result = syncAutos();
    expect(result.body).toContain('named("Auto")');
    expect(result.pathLinks).toEqual([{ id: "route", symbol: "route" }]);
    expect(result.body).not.toMatch(/notStarted|not_started/);
    useProjectStore.setState({ paths: { blank }, autos: {} });
    expect(syncAutos()).toEqual({ imports: "", body: "", pathLinks: [] });
    const drivesBlank: AutoProject = { ...auto("drives", "Drives blank"), root: { kind: "group", type: "sequence", id: "drives-root",
      children: [{ kind: "composer", id: "drives-path", composerId: "blank" }] } };
    useProjectStore.setState({ paths: { route: path(), blank }, autos: { auto: auto(), drives: drivesBlank } });
    expect(() => syncAutos()).toThrow(/^Drives blank: Not started has no waypoints\. Add waypoints to it or pick a different path\.$/);
  });

  it("writes a path with only its start waypoint, and refuses an auto that drives it", () => {
    const lone: PathProject = { ...path("lone", "Lone"), waypoints: [{ x: 2, y: 3, heading: { fixedRad: 0 } }] };
    useProjectStore.setState({ paths: { route: path(), lone }, autos: { auto: auto() } });
    expect(syncAutos().body).toMatch(/\blone =/);
    const drivesLone: AutoProject = { ...auto("drives", "Drives lone"), root: { kind: "group", type: "sequence", id: "drives-root",
      children: [{ kind: "composer", id: "drives-path", composerId: "lone" }] } };
    useProjectStore.setState({ autos: { auto: auto(), drives: drivesLone } });
    expect(() => syncAutos()).toThrow(/^Drives lone: Lone has only a start waypoint\. Add a waypoint to drive to, or pick a different path\.$/);
  });

  it("refuses two autos with one name that run differently while autos go on the chooser, naming both, and writes them while they don't", () => {
    // two autos of one name with the same steps are one auto to every registry, which keeps one of them.
    useProjectStore.setState({ paths: { route: path() }, autos: {
      left: { ...auto("left", "Score"), folder: "Left" }, right: { ...auto("right", "Score"), folder: "Right" } } });
    expect(syncAutos().body.match(/named\("Score"\)/g)).toHaveLength(2);
    const right = auto("right", "Score");
    right.root.children.push({ kind: "wait", id: "right-wait", seconds: 1 });
    useProjectStore.setState({ autos: { left: { ...auto("left", "Score"), folder: "Left" }, right: { ...right, folder: "Right" } } });
    expect(() => syncAutos()).toThrow(
      /^Two autos are named "Score" \(Left\/Score, Right\/Score\), and the auto chooser on the robot takes one auto per name\. Rename one of them\.$/);
    useSettingsStore.setState({ robotCode: { ...useSettingsStore.getState().robotCode,
      [language]: { homes: { autos: { path: "Autos", kind: "file" } }, chooser: false } } });
    expect(syncAutos().body).not.toMatch(/named\("Score"\)/);
  });

  it("refuses conflicting explicit code names", () => {
    useProjectStore.setState({ paths: { route: { ...path(), codeName: "myPath" }, other: { ...path("other"), codeName: "myPath" } } });
    expect(() => syncAutos()).toThrow(/already used|conflict|same|reserved/i);
  });

  it("reflects renamed and deleted definitions", () => {
    useProjectStore.setState({ paths: { route: { ...path(), codeName: "oldName" } } });
    expect(syncAutos().body).toContain("oldName =");
    useProjectStore.setState({ paths: { route: { ...path(), codeName: "newName" } } });
    expect(syncAutos().pathLinks).toEqual([{ id: "route", symbol: "newName" }]);
    const renamed = syncAutos().body;
    expect(renamed).toContain("newName =");
    expect(renamed).not.toContain("oldName");
    useProjectStore.setState({ paths: {} });
    expect(syncAutos().body).toBe("");
  });

  it("includes current path edits without mutating the saved path", () => {
    const saved = path();
    useProjectStore.setState({ paths: { route: saved } });
    useEditorStore.setState({ screen: { view: "path", id: saved.id }, openPathId: saved.id, dirty: true, pathId: saved.id, pathName: "Edited", codeName: "editedPath", maxV: 3, maxA: 4, maxC: 5,
      waypoints: [{ x: 2, y: 3, heading: { fixedRad: 0 } }, { x: 4, y: 3, heading: "any" }] });
    expect(syncAutos().body).toContain("editedPath =");
    expect(syncAutos().body).toContain(language === "cpp" ? CPP_START : language === "python" ? "Pose2d(2, 3, Rotation2d(0))" : "Pose2d(2, 3, new Rotation2d(0))");
    expect(useProjectStore.getState().paths.route).toBe(saved);
    expect(saved.waypoints[0].x).toBe(1);
  });

  it("includes open auto edits", () => {
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: auto() } });
    useAutoEditorStore.setState({ auto: { ...auto(), codeName: "currentAuto" }, dirty: true });
    useEditorStore.setState({ screen: { view: "auto", id: "auto" } });
    expect(syncAutos().body).toContain("currentAuto =");
  });

  it("includes the edits of a path open beside the auto, and of the auto, and holds for either's draft", () => {
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: auto() } });
    useAutoEditorStore.setState({ auto: { ...auto(), codeName: "currentAuto" }, dirty: true });
    useEditorStore.setState({ screen: { view: "auto", id: "auto" }, openPathId: "route", pathId: "route", dirty: true,
      pathName: "Edited", codeName: "editedPath", waypoints: [{ x: 2, y: 3, heading: { fixedRad: 0 } }, { x: 4, y: 3, heading: "any" }] });
    const body = syncAutos().body;
    expect(body).toContain("currentAuto =");
    expect(body).toContain(language === "cpp" ? CPP_START : language === "python" ? "Pose2d(2, 3, Rotation2d(0))" : "Pose2d(2, 3, new Rotation2d(0))");
    useEditorStore.setState({ codeBlocked: true });
    expect(() => syncAutos()).toThrow("incomplete or invalid code");
    // closed, the path's editor state is not the path's any more.
    useEditorStore.setState({ codeBlocked: true, openPathId: null });
    expect(syncAutos().body).not.toContain(language === "cpp" ? CPP_START : language === "python" ? "Pose2d(2, 3, Rotation2d(0))" : "Pose2d(2, 3, new Rotation2d(0))");
  });


  it("does not reintroduce a deleted document still present in an editor", () => {
    useAutoEditorStore.setState({ auto: auto() });
    useEditorStore.setState({ pathId: "route", waypoints: path().waypoints });
    expect(syncAutos()).toEqual({ imports: "", body: "", pathLinks: [] });
  });

  it("preserves home-screen renames despite stale clean editor snapshots", () => {
    useEditorStore.setState({ screen: { view: "home" }, pathId: "route", pathName: "Old path", waypoints: path().waypoints });
    useAutoEditorStore.setState({ auto: { ...auto(), name: "Old auto" } });
    useProjectStore.setState({ paths: { route: { ...path(), name: "Renamed path" } }, autos: { auto: { ...auto(), name: "Renamed auto" } } });
    const { body } = syncAutos();
    for (const name of ["renamedPath", "renamedAuto"]) expect(body).toContain(`${S(language, name)} =`);
    expect(body).not.toMatch(/oldPath|oldAuto|old_path|old_auto/);
  });

  it("keeps unrelated and opposite-alliance paths independent", () => {
    const blue = path("blue");
    const red = path("red", "Red path");
    red.origin = "red";
    red.waypoints = [{ x: 15, y: 7, heading: { fixedRad: Math.PI } }, { x: 12, y: 6, heading: "any" }];
    const neutral = { ...path("neutral", "Neutral path"), origin: "neutral" as const };
    useProjectStore.setState({ paths: { blue, red, neutral } });
    const { body } = syncAutos();
    for (const name of ["route", "redPath", "neutralPath"]) expect(body.match(new RegExp(`\\b${S(language, name)} =`, "g"))).toHaveLength(1);
    expect(body).not.toMatch(/\.(?:drive|run)\(/);
  });

  it("binds the footprint of a command an auto runs on a drive, which the path's own code does not state", () => {
    const extended = auto();
    extended.root.children = [{ kind: "composer", id: "auto-path", composerId: "route", commands: [{ id: "c", phase: "before", commandId: "deploy" }] }];
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: extended } });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "deploy", label: "deploy",
      effect: { kind: "set", target: { inline: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } } },
      codeRefs: { java: "deploy", python: "deploy", cpp: "deploy" }, driveOwnership: "none" }] } });
    const { body, imports } = syncAutos();
    // C++ passes the command by the handle robot code holds, named apart from its factory.
    expect(body).toContain(language === "java" ? ".runBefore(deploy)" : language === "python" ? ".run_before(deploy)" : ".run_before(deploy2)");
    expect(body).toContain(language === "java" ? 'Tempo.commands().bind("deploy", deploy, CommandEffect.set(RobotExtension.rect(0.3, 0, 0, 0)));'
      : language === "python" ? 'Tempo.commands().bind("deploy", deploy, CommandEffect.set(RobotExtension.rect(0.3, 0, 0, 0)))'
        : 'tempo::Tempo::commands().bind("deploy", deploy2, tempo::CommandEffect::set(tempo::RobotExtension::rect(0.3, 0, 0, 0)));');
    expect(body).not.toMatch(/\.extension\(/);
    if (language === "python") expect(imports).toContain("from tempo.command_effect import CommandEffect");
  });

  it("refuses a drive's footprint bound to a command object another footprint names, in the languages that share it", () => {
    const shared = auto();
    shared.root.children = [{ kind: "composer", id: "auto-path", composerId: "route", commands: [{ id: "c", phase: "before", commandId: "deploy" },
      { id: "s", phase: "after", commandId: "stow" }] }];
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: shared } });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
      { id: "deploy", label: "Deploy", effect: { kind: "set", target: { inline: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } } },
        codeRefs: { java: "arm", python: "arm", cpp: "makeDeploy" }, driveOwnership: "none" },
      { id: "stow", label: "Stow", effect: { kind: "clear" }, codeRefs: { java: "arm", python: "arm", cpp: "makeStow" }, driveOwnership: "none" }] } });
    if (language === "cpp") expect(syncAutos().body).toContain("CommandEffect::clear()");
    else expect(() => syncAutos()).toThrow(/^Auto: Deploy and Stow are both arm in (?:Java|Python) code but have different footprints/);
  });

  it("resolves command extension effects without mutating the path", () => {
    const saved = path();
    saved.waypoints[1].events = [{ id: "event", name: "deploy", phase: "before" }];
    useProjectStore.setState({ paths: { route: saved } });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "deploy", label: "deploy",
      effect: { kind: "set", target: { inline: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } } },
      codeRefs: { java: "deploy", python: "deploy", cpp: "deploy" }, driveOwnership: "none" }] } });
    const result = syncAutos();
    expect(result.body).toContain(language === "cpp" ? ".extension(tempo::RobotExtension::rect(0.3, 0, 0, 0))" : ".extension(RobotExtension.rect(0.3, 0, 0, 0))");
    expect(saved.waypoints[1].extension).toBeUndefined();
    expect(saved.waypoints[1].extensionMode).toBeUndefined();
  });

  it("refuses missing references and invalid numeric values", () => {
    useProjectStore.setState({ autos: { auto: auto() } });
    expect(() => syncAutos()).toThrow(/no longer exists|missing/i);
    const unresolved = auto();
    unresolved.root.children.push({ kind: "command", id: "gone-step", commandId: "gone" });
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: unresolved } });
    expect(() => syncAutos()).toThrow(/no longer in Commands/);
    const invalid = path(); invalid.waypoints[1].x = NaN;
    useProjectStore.setState({ paths: { route: invalid }, autos: {} });
    expect(() => syncAutos()).toThrow("invalid number");
  });

  it("refuses invalid code-name drafts", () => {
    useProjectStore.setState({ paths: { route: { ...path(), codeName: "bad name" } } });
    expect(() => syncAutos()).toThrow();
  });



});

describe("sync generation guards", () => {
  it.each(["path", "auto"])("pauses for incomplete %s code", (editor) => {
    if (editor === "path") useEditorStore.setState({ screen: { view: "path", id: "route" }, openPathId: "route", pathId: "route", codeBlocked: true });
    if (editor === "auto") {
      useEditorStore.setState({ screen: { view: "auto", id: "auto" } });
      useAutoEditorStore.setState({ auto: auto(), codeBlocked: true });
    }
    expect(() => syncAutos()).toThrow("incomplete or invalid code");
  });

  it("refuses nonfinite auto data", () => {
    useProjectStore.setState({ autos: { auto: { ...auto(), updatedAt: NaN } } });
    expect(() => syncAutos()).toThrow("invalid number");
  });

  it("uses WPILib 2027 names for autos and configuration", () => {
    useSettingsStore.setState({ defaultLang: "java", wpilibYear: "2027" });
    useProjectStore.setState({ paths: { route: path() } });
    const config = useRobotStore.getState().config;
    for (const imports of [autosFileCode("java").imports, robotSetupCode(config, "java", "2027", defaultPathLimits(useSettingsStore.getState(), config)).imports]) {
      expect(imports).toContain("org.wpilib.");
      expect(imports).not.toContain("edu.wpi.first.");
    }
  });

  it("keeps fresh C++ command instances for every authored occurrence", () => {
    useSettingsStore.setState({ defaultLang: "cpp" });
    const item = auto();
    item.root.children.push({ kind: "command", id: "first-command", commandId: "shoot" }, { kind: "command", id: "second-command", commandId: "shoot" });
    useProjectStore.setState({ paths: { route: path() }, autos: { auto: item } });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "shoot", label: "Shoot", effect: { kind: "none" },
      codeRefs: { java: "shoot", python: "shoot", cpp: "makeShoot" }, driveOwnership: "none" }] } });
    const { body } = syncAutos();
    expect(body.match(/makeShoot\(\)/g)).toHaveLength(2);
    const moved = [...body.matchAll(/std::move\((\w+)\)/g)].map((match) => match[1]);
    expect(moved).toHaveLength(2);
    expect(new Set(moved).size).toBe(2);
    moved.forEach((symbol) => expect(body).toContain(`auto ${symbol} = makeShoot();`));
  });
});
