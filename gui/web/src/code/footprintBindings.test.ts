// a Library command with a footprint effect that an auto runs on a drive's own run: code binds it
// to its effect (Tempo.commands().bind) wherever the run's legs differ from the path's, so the
// robot's footprint inference plans the legs the preview plans. A path's own extension stays the
// path's, on its legs.
import { describe, expect, it } from "vitest";
import { QuantityError } from "../units/measurements";
import { generateRoutineSource } from "./codegen";
import { parseAutoCode } from "./lowerSetlist";
import { authoredRegion } from "./emit";
import type { AutoCodegenLookup } from "./autoIr";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { buildEffectMap } from "../features/bindings/extensionResolve";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import type { RunCommand, SetlistNode } from "../features/autos/tree";
import type { NamedCommand } from "../features/robot/robotStore";

const LANGS = ["java", "python", "cpp"] as const;
const OUT = { frontM: 0.5, backM: 0, leftM: 0, rightM: 0 };
const COMMANDS = [
  { id: "intake", label: "Intake", effect: { kind: "set", target: { inline: OUT } }, driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" } },
  { id: "spin", label: "Spin", effect: { kind: "transient", target: { inline: { frontM: 0, backM: 0.2, leftM: 0, rightM: 0 } } }, driveOwnership: "none",
    codeRefs: { java: "spin", python: "spin", cpp: "MakeSpin" } },
  { id: "stow", label: "Stow", effect: { kind: "clear" }, driveOwnership: "none", codeRefs: { java: "stow", python: "stow", cpp: "MakeStow" } },
  { id: "later", label: "Later", effect: { kind: "set", target: { inline: OUT } }, driveOwnership: "none", codeRefs: { java: "later()", python: "later()", cpp: "MakeLater" } },
  { id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "shoot", python: "shoot", cpp: "MakeShoot" } },
] as unknown as NamedCommand[];
const PATH: PathProject = { id: "path", name: "Pickup", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 2, maxA: 1, maxC: 2,
  waypoints: [[2, 2], [5, 2], [8, 2]].map(([x, y], index) => ({ id: `w${index}`, x, y, heading: "any" as const })) };

const auto = (...children: SetlistNode[]): AutoProject => ({ id: "auto", name: "Score", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "root", type: "sequence", children } });
const drive = (commands: RunCommand[], id = "d", path = PATH.id): SetlistNode => ({ kind: "composer", id, composerId: path, commands });
const lookup = (path: PathProject = PATH, effects = true): AutoCodegenLookup => ({ composer: (id) => id === path.id ? path : undefined, setlist: () => undefined,
  namedCommands: buildNamedCommandLookup(COMMANDS), ...(effects ? { effects: buildEffectMap(COMMANDS, []) } : {}) });
const source = (document: AutoProject, lang: (typeof LANGS)[number], path: PathProject = PATH, effects = true) => {
  const result = generateRoutineSource(document, lang, lookup(path, effects));
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return result.value;
};
const binds = (text: string) => text.split("\n").filter((line) => line.includes("commands().bind("));

describe("a drive's own command with a footprint", () => {
  it("is bound to its effect before the Setlists, in each language's spelling, with every footprint the run's walk meets", () => {
    const document = auto(drive([{ id: "a", phase: "before", commandId: "intake" }, { id: "b", leg: "w2", phase: "during", commandId: "spin" },
      { id: "c", leg: "w2", phase: "after", commandId: "stow" }, { id: "e", phase: "during", commandId: "shoot" }]));
    const java = source(document, "java").source;
    expect(binds(java)).toEqual([
      'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));',
      'Tempo.commands().bind("Spin", spin, CommandEffect.whileRunning(RobotExtension.rect(0, 0.2, 0, 0)));',
      'Tempo.commands().bind("Stow", stow, CommandEffect.clear());',
    ]);
    expect(java.indexOf("// Footprints")).toBeGreaterThan(java.indexOf("Composer pickup"));
    expect(java.indexOf("// Footprints")).toBeLessThan(java.indexOf("Setlist score"));
    const python = source(document, "python").source;
    expect(python).toContain("from tempo.command_effect import CommandEffect");
    expect(binds(python)).toEqual([
      'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)))',
      'Tempo.commands().bind("Spin", spin, CommandEffect.while_running(RobotExtension.rect(0, 0.2, 0, 0)))',
      'Tempo.commands().bind("Stow", stow, CommandEffect.clear())',
    ]);
    // C++ binds the handle the run passes.
    expect(binds(source(document, "cpp").source)).toEqual([
      'tempo::Tempo::commands().bind("Intake", Intake, tempo::CommandEffect::set(tempo::RobotExtension::rect(0.5, 0, 0, 0)));',
      'tempo::Tempo::commands().bind("Spin", Spin, tempo::CommandEffect::while_running(tempo::RobotExtension::rect(0, 0.2, 0, 0)));',
      'tempo::Tempo::commands().bind("Stow", Stow, tempo::CommandEffect::clear());',
    ]);
  });

  it("binds a Clear on the path the run's own footprint meets, and each command once", () => {
    const stowing: PathProject = { ...PATH, waypoints: PATH.waypoints.map((waypoint, index) => index === 2
      ? { ...waypoint, events: [{ id: "e", name: "Stow", phase: "before" as const }] } : waypoint) };
    const document = auto(drive([{ id: "a", phase: "before", commandId: "intake" }]), drive([{ id: "b", phase: "before", commandId: "intake" }], "d2"));
    expect(binds(source(document, "java", stowing).source)).toEqual([
      'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));',
      'Tempo.commands().bind("Stow", stow, CommandEffect.clear());',
    ]);
  });

  it("binds every footprint the auto adds to a drive, and none only the path runs, or with no effects given", () => {
    const extended: PathProject = { ...PATH, waypoints: PATH.waypoints.map((waypoint, index) => index === 1
      ? { ...waypoint, events: [{ id: "e", name: "Intake", phase: "before" as const }] } : waypoint) };
    const intake = 'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));';
    for (const lang of LANGS) {
      const own = source(auto(drive([])), lang, extended).source;
      expect(binds(own)).toEqual([]);
      expect(own).not.toContain("Footprints");
      expect(binds(source(auto(drive([{ id: "a", phase: "before", commandId: "intake" }])), lang, PATH, false).source)).toEqual([]);
    }
    // the whole drive's After changes no leg, and the auto states it all the same.
    expect(binds(source(auto(drive([{ id: "a", phase: "after", commandId: "intake" }])), "java").source)).toEqual([intake]);
    // the path's legs already carry Intake's extension; its connecting drive plans with the run's Before.
    expect(binds(source(auto(drive([{ id: "a", phase: "before", commandId: "intake" }])), "java", extended).source)).toEqual([intake]);
  });

  it("leaves a path's own footprint to the path where the auto's changes another leg", () => {
    const spinning: PathProject = { ...PATH, waypoints: PATH.waypoints.map((waypoint, index) => index === 1
      ? { ...waypoint, events: [{ id: "e", name: "Spin", phase: "during" as const }] } : waypoint) };
    const document = auto(drive([{ id: "a", leg: "w2", phase: "before", commandId: "intake" }]));
    expect(binds(source(document, "java", spinning).source)).toEqual(['Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));']);
  });

  it("binds every Clear the source's paths run once the auto binds a Set, which would carry past them otherwise", () => {
    const back: PathProject = { ...PATH, id: "back", name: "Back", waypoints: PATH.waypoints.map((waypoint, index) => index === 2
      ? { ...waypoint, events: [{ id: "f", name: "Stow", phase: "before" as const }] } : waypoint) };
    const document = auto(drive([{ id: "a", phase: "before", commandId: "intake" }]), drive([], "d2", "back"));
    const lookups: AutoCodegenLookup = { ...lookup(), composer: (id) => id === PATH.id ? PATH : id === back.id ? back : undefined };
    const result = generateRoutineSource(document, "python", lookups);
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    expect(binds(result.value.source)).toEqual(['Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)))',
      'Tempo.commands().bind("Stow", stow, CommandEffect.clear())']);
    // no Set bound, no Clear to state.
    const clearing = generateRoutineSource(auto(drive([{ id: "a", leg: "w2", phase: "during", commandId: "spin" }]), drive([], "d2", "back")), "python", lookups);
    if (!clearing.ok) throw new Error(JSON.stringify(clearing.issues));
    expect(binds(clearing.value.source)).toEqual(['Tempo.commands().bind("Spin", spin, CommandEffect.while_running(RobotExtension.rect(0, 0.2, 0, 0)))']);
  });

  it("leaves a run with a command Java or Python names by a method to its validation note, and binds it in C++", () => {
    const document = auto(drive([{ id: "a", phase: "before", commandId: "later" }]));
    expect(binds(source(document, "java").source)).toEqual([]);
    expect(source(document, "python").source).not.toContain("CommandEffect");
    expect(binds(source(document, "cpp").source)).toEqual([
      'tempo::Tempo::commands().bind("Later", Later, tempo::CommandEffect::set(tempo::RobotExtension::rect(0.5, 0, 0, 0)));']);
  });

  it.each(LANGS)("reads back and writes the same source again in %s", (lang) => {
    const document = auto(drive([{ id: "a", phase: "before", commandId: "intake" }, { id: "b", leg: "w2", phase: "during", commandId: "spin" }]));
    const first = source(document, lang);
    const parsed = parseAutoCode(authoredRegion(first.regions).text, lang, { current: document, paths: { [PATH.id]: PATH }, autos: {},
      commands: buildNamedCommandLookup(COMMANDS) });
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc.root).toEqual(document.root);
    expect(source(parsed.doc, lang).source).toBe(first.source);
  });
});
