// a command marked on a method has the code name `name()`: generated Java and Python
// call it, and reading the code back names the same command.
import { describe, expect, it } from "vitest";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { buildCommandCallMap, buildEffectMap } from "../features/bindings/extensionResolve";
import type { RobotConfig } from "../features/robot/robotStore";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parsePathCode } from "./lowerComposer";
import { parseAutoCode } from "./lowerSetlist";
import { AUTO_LOOKUP, AUTOS, DEPOT_RUN, PATHS, ROBOT } from "./testFixtures";
import { normalizeFactoryReferences, supplierParameter } from "./factoryReferences";

const METHOD_LANGS = ["java", "python"] as const;

/** the fixture robot with its Intake command marked on a method in Java and Python. */
function methodRobot(): RobotConfig {
  const robot = structuredClone(ROBOT);
  robot.commands = robot.commands!.map((command) => command.id !== "cmd-intake" ? command
    : { ...command, codeRefs: { java: "intake()", python: "intake()", cpp: "makeIntakeCommand" } });
  return robot;
}

const SETLIST: AutoProject = {
  id: "method-auto", name: "Method Auto", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "m-root", type: "sequence", children: [
    { kind: "command", id: "m-1", commandId: "cmd-intake" },
    { kind: "group", id: "m-2", type: "parallel", children: [
      { kind: "command", id: "m-2a", commandId: "cmd-intake" },
      { kind: "command", id: "m-2b", commandId: "cmd-shoot" },
    ] },
  ] },
};

describe("a Setlist step on a command method", () => {
  it.each(METHOD_LANGS)("calls the method and reads it back in %s", (lang) => {
    const commands = buildNamedCommandLookup(methodRobot());
    const lookup = { ...AUTO_LOOKUP, namedCommands: commands };
    const emitted = emitDocumentCode("auto", SETLIST, lang, { auto: lookup });
    expect(emitted.ok, JSON.stringify(emitted)).toBe(true);
    if (!emitted.ok) return;
    expect(emitted.full).toContain("intake()");
    expect(emitted.full).not.toMatch(/\bStep\b/);
    const parsed = parseAutoCode(authoredRegion(emitted.regions).text, lang, {
      current: SETLIST, paths: PATHS, autos: { ...AUTOS, [SETLIST.id]: SETLIST }, commands,
    });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    const again = emitDocumentCode("auto", parsed.doc, lang, { auto: lookup });
    expect(again.ok && again.full).toBe(emitted.full);
  });
});

describe("a path event and fail case on a command method", () => {
  const path: PathProject = {
    ...structuredClone(DEPOT_RUN),
    waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 3, y: 1, heading: "any", events: [{ id: "e-1", name: "Intake", phase: "after" }],
        failCase: { timeoutSec: 2, command: "Intake" } },
    ],
    rotTargets: [], constraintZones: [],
  };

  it.each(METHOD_LANGS)("calls the method by the alias and reads the alias back in %s", (lang) => {
    const robot = methodRobot();
    const calls = buildCommandCallMap(robot.commands!);
    const effects = buildEffectMap(robot.commands!, robot.extensions ?? []);
    const emitted = emitDocumentCode("path", path, lang, { effects, calls });
    expect(emitted.ok, JSON.stringify(emitted)).toBe(true);
    if (!emitted.ok) return;
    expect(emitted.full).toContain(lang === "java" ? ".runAfter(intake())" : ".run_after(intake())");
    expect(emitted.full).toContain(lang === "java" ? ".runOnFailure(intake())" : ".run_on_failure(intake())");
    const parsed = parsePathCode(authoredRegion(emitted.regions).text, lang, { current: path, effects, calls });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.waypoints[1].events?.map((event) => event.name)).toEqual(["Intake"]);
    expect(parsed.doc.waypoints[1].failCase?.command).toBe("Intake");
  });

  it("keeps the alias in C++, where every command is already a factory", () => {
    const robot = methodRobot();
    const emitted = emitDocumentCode("path", path, "cpp", { calls: buildCommandCallMap(robot.commands!) });
    expect(emitted.ok && emitted.full).toContain(".run_after(Intake)");
  });

  it("refuses a call that names no command method", () => {
    const parsed = parsePathCode("Composer x = Composer.startAt(new Pose2d(1, 1, 0)).to(3, 1).runAfter(eject());", "java",
      { current: path, effects: new Map(), calls: new Map() });
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.message).toContain("`eject()` isn't a command");
  });
});

describe("a Setlist that drives a path with a method command", () => {
  // an older command keeps a stored name that differs from its label; path events were
  // written with the name.
  const robot = methodRobot();
  robot.commands = robot.commands!.map((command) => command.id !== "cmd-intake" ? command
    : { ...command, name: "intakeCmd", label: "Intake" });
  const path: PathProject = {
    ...structuredClone(DEPOT_RUN), id: "path-intake-events", name: "Intake Run",
    waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 3, y: 1, heading: "any", events: [{ id: "e-1", name: "intakeCmd", phase: "after" }] },
    ],
    rotTargets: [], constraintZones: [],
  };
  const auto: AutoProject = {
    id: "auto-intake-events", name: "Intake Events", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
    root: { kind: "group", id: "ie-root", type: "sequence", children: [{ kind: "composer", id: "ie-1", composerId: path.id }] },
  };

  it.each(METHOD_LANGS)("calls the method in the Setlist's own Composer in %s", (lang) => {
    const commands = buildNamedCommandLookup(robot);
    const paths = { ...PATHS, [path.id]: path };
    const lookup = { ...AUTO_LOOKUP, namedCommands: commands, composer: (id: string) => paths[id] };
    const emitted = emitDocumentCode("auto", auto, lang, { auto: lookup });
    expect(emitted.ok, JSON.stringify(emitted)).toBe(true);
    if (emitted.ok) expect(emitted.full).toContain(lang === "java" ? ".runAfter(intake())" : ".run_after(intake())");
  });
});

describe("generated Python names", () => {
  it("never take the name of a command function the autos call", () => {
    const commands = buildNamedCommandLookup(methodRobot());
    const namedPath: PathProject = { ...structuredClone(DEPOT_RUN), id: "path-named-intake", name: "intake" };
    const paths = { ...PATHS, [namedPath.id]: namedPath };
    const auto: AutoProject = {
      id: "auto-shadow", name: "Shadow", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group", id: "sh-root", type: "sequence", children: [
        { kind: "composer", id: "sh-1", composerId: namedPath.id },
        { kind: "command", id: "sh-2", commandId: "cmd-intake" },
      ] },
    };
    const lookup = { ...AUTO_LOOKUP, namedCommands: commands, composer: (id: string) => paths[id] };
    const emitted = emitDocumentCode("auto", auto, "python", { auto: lookup });
    expect(emitted.ok, JSON.stringify(emitted)).toBe(true);
    if (!emitted.ok) return;
    expect(emitted.full).not.toMatch(/^intake = /m);
    expect(emitted.full).toContain(".then(intake())");
  });
});

describe("a Java method's supplier", () => {
  it("names a method whose field is in the body too apart, and reads any of its suppliers back as the method", () => {
    expect(supplierParameter("intake", () => false)).toBe("intakeSupplier");
    expect(supplierParameter("intake", (name) => name === "intakeSupplier")).toBe("intakeSupplier2");
    const text = ".then(intake).then(intakeSupplier.get()).then(intakeSupplier2.get()).when(() -> readySupplier.getAsBoolean(), ready)";
    expect(normalizeFactoryReferences(text, "java", ["intake()", "ready"], ["ready()"]))
      .toBe(".then(intake).then(intake()).then(intake()).when(() -> ready(), ready)");
    // a method registered under the supplier's own name keeps it.
    expect(normalizeFactoryReferences(".then(intakeSupplier.get())", "java", ["intake()", "intakeSupplier()"], []))
      .toBe(".then(intakeSupplier())");
    expect(normalizeFactoryReferences(".then(intakeSupplier.get())", "python", ["intake()"], [])).toBe(".then(intakeSupplier.get())");
  });
});
