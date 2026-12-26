import { afterEach, describe, expect, it } from "vitest";
import type { PathProject } from "../../workspace/projectStore";
import type { Waypoint } from "./pathEditorStore";
import { NO_COMMAND_CALLS, buildCommandCallMap } from "../bindings/extensionResolve";
import { NO_SENSORS } from "../bindings/sensorLookup";
import { PathCheckError, drivenPathChecks, pathChecks } from "./pathChecks";
import { generatePathCode } from "../../code/codegen";
import { usePackStore } from "../packs/packStore";
import { DEFAULT_BUNDLED_PACK } from "../packs/bundledRegistry";
import { packDefaultIssues } from "./pathIssues";
import { SI_UNITS, formatQuantityText } from "../../units/measurements";

const path = (leg: Partial<Waypoint>, over: Partial<PathProject> = {}): PathProject => ({
  id: "run", name: "Run", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: "any", ...leg }], ...over,
});
const check = (doc: PathProject, language: "java" | "python" | "cpp" = "java", calls = NO_COMMAND_CALLS) =>
  pathChecks(doc, language, NO_SENSORS, calls);

describe("path checks", () => {
  it("refuses a typed End when no language can write, for every language, keyed without a language", () => {
    for (const until of ["a.b", "ready(1)", "not ready", "while"]) {
      for (const language of ["java", "python", "cpp"] as const) {
        const [found, ...rest] = check(path({ until }), language);
        expect(rest).toEqual([]);
        expect(found).toMatchObject({ code: "unsafe-name", path: "waypoints.1.until", waypoint: 1, key: "run\u0000unsafe-name\u0000waypoints.1.until" });
        expect(found.language).toBeUndefined();
      }
    }
    expect(check(path({ until: "a.b" }))[0].message)
      .toBe("Waypoint 1: Unsafe end-when predicate identifier 'a.b'. Use a plain name, or a Java method's name followed by ().");
    expect(check(path({ until: "while" }))[0].message)
      .toBe("Waypoint 1: Unsafe end-when predicate identifier 'while'. It is a reserved word in Java, Python and C++.");
  });

  it("refuses a reserved word only in the languages that reserve it", () => {
    expect(check(path({ until: "def" }), "java")).toEqual([]);
    expect(check(path({ until: "def" }), "python")).toEqual([{
      code: "unsafe-name", path: "waypoints.1.until", waypoint: 1, language: "python", key: "run\u0000unsafe-name\u0000waypoints.1.until\u0000python",
      message: "Waypoint 1: Unsafe end-when predicate identifier 'def' for Python code generation. It is a reserved word in Python.",
    }]);
    expect(check(path({ until: "new()" }), "python")).toEqual([]);
    expect(check(path({ until: "new()" }), "cpp")[0]).toMatchObject({ language: "cpp" });
    expect(check(path({ until: "atSpeed()" }), "cpp")).toEqual([]);
  });

  it("judges a command name by how each language writes it", () => {
    const events = [{ id: "e", name: "score high", phase: "after" as const }];
    expect(check(path({ events }), "python")[0]).toMatchObject({ code: "unsafe-name", path: "waypoints.1.events.0.name" });
    expect(check(path({ events }), "python")[0].language).toBeUndefined();
    // Java writes the command's code name and C++ its handle, scoreHigh; Python, with no code name, writes the alias itself.
    const calls = buildCommandCallMap([{ id: "score", label: "score high", codeRefs: { java: "score()", python: "", cpp: "" } }]);
    expect(check(path({ events }), "java", calls)).toEqual([]);
    expect(check(path({ events }), "cpp", calls)).toEqual([]);
    expect(check(path({ events }), "python", calls)[0]).toMatchObject({ language: "python",
      message: "Waypoint 1: Unsafe event command identifier 'score high' for Python code generation. "
        + "Use only letters, digits, and underscores, and don't start with a digit (no dots, parentheses, or spaces)." });
    // a command whose label is not a name is written by its code name in Java and Python and by its handle in C++.
    const spinUp = buildCommandCallMap([{ id: "spin", label: "Spin up", codeRefs: { java: "spinUp", python: "spin_up", cpp: "makeSpinUp" } }]);
    const hooks = [{ id: "e", name: "Spin up", phase: "during" as const }];
    for (const language of ["java", "python", "cpp"] as const) expect(check(path({ events: hooks }), language, spinUp)).toEqual([]);
    // a hook no command is named by is written as typed, so it has to be a name.
    expect(check(path({ events: [{ id: "e", name: "Spin down", phase: "during" as const }] }), "java", spinUp)[0]).toMatchObject({
      message: "Waypoint 1: Unsafe event command identifier 'Spin down'. "
        + "Use only letters, digits, and underscores, and don't start with a digit (no dots, parentheses, or spaces)." });
    expect(check(path({ failCase: { timeoutSec: 1, command: "back-up" } }))[0])
      .toMatchObject({ code: "unsafe-name", path: "waypoints.1.failCase.command", waypoint: 1 });
    expect(check(path({ failCase: { timeoutSec: 1, command: "  " } }))).toEqual([]);
  });

  it("checks a leg's options only on the legs the emitter writes", () => {
    const start = { x: 1, y: 1, heading: { fixedRad: 0 } as const, events: [{ id: "e", name: "a.b", phase: "after" as const }], until: "a.b",
      keepIn: { kind: "near" as const, id: "wing", distM: 1 } };
    expect(check({ ...path({}), waypoints: [start, { x: 3, y: 1, heading: "any" }] })).toEqual([]);
  });

  it("refuses the field values the emitter will not write", () => {
    const codes = (doc: PathProject) => check(doc).map((found) => [found.code, found.path, found.waypoint]);
    expect(codes(path({ keepIn: { kind: "near", id: "wing", distM: 1 } }))).toEqual([["invalid-keep-in", "waypoints.1.keepIn", 1]]);
    expect(codes(path({ crossings: [{ terrainId: " ", allowanceM: 0, target: { xM: 4, yM: 2 } }] })))
      .toEqual([["invalid-crossing-target", "waypoints.1.crossings.0.terrainId", 1]]);
    expect(codes(path({}, { origin: "purple" as never }))).toEqual([["invalid-path-data", "origin", undefined]]);
    expect(codes(path({}, { resetOdometry: "yes" as never }))).toEqual([["invalid-path-data", "resetOdometry", undefined]]);
    // an unknown speed level also leaves the leg without usable limits.
    expect(codes(path({ preset: "WARP" as never }))[0]).toEqual(["invalid-path-data", "waypoints.1.preset", 1]);
    expect(codes(path({ curve: "wiggly" as never }))).toEqual([["invalid-path-data", "waypoints.1.curve", 1]]);
    expect(codes(path({ follow: "stanley" }))).toEqual([["invalid-path-data", "waypoints.1.follow", 1]]);
    expect(codes(path({ crossings: [{ terrainId: "bump", allowanceM: -1 }] })))
      .toEqual([["invalid-crossing-depth", "waypoints.1.crossings.0.allowanceM", 1]]);
  });

  it("is what the path emitter refuses with, and the path's name leads each driven message", () => {
    for (const doc of [path({ until: "a.b" }), path({ keepIn: { kind: "near", id: "wing", distM: 1 } }), path({}, { origin: "purple" as never })]) {
      const first = check(doc)[0];
      let thrown: unknown;
      try { generatePathCode(doc, "java"); } catch (error) { thrown = error; }
      expect(thrown).toBeInstanceOf(PathCheckError);
      expect((thrown as PathCheckError).check).toEqual(first);
      expect(drivenPathChecks(doc, "java", NO_SENSORS, NO_COMMAND_CALLS)[0].message).toBe(`Run: ${first.message}`);
    }
  });
});

// the bundled REBUILT pack (bumpRight is bumpLeft's mirrorH copy) with an avoid zone and a red-only region.
const PACK = `${DEFAULT_BUNDLED_PACK.toml}
[[regions]]
id = "keepOut"
shape = "rectangle"
minM = [6.0, 0.5]
maxM = [7.0, 1.0]
effect = "avoid"

[[regions]]
id = "redOnly"
shape = "rectangle"
minM = [10.0, 0.5]
maxM = [11.0, 1.0]
alliance = "red"
`;

describe("references to the active game pack", () => {
  afterEach(() => usePackStore.setState(usePackStore.getInitialState(), true));
  const activate = () => usePackStore.setState({ packs: { p: { id: "p", toml: PACK, createdAt: 0, updatedAt: 0 } }, activePackId: "p" });
  const found = (doc: PathProject) => check(doc).map((entry) => [entry.code, entry.path, entry.waypoint]);
  const cross = (terrainId: string) => path({ crossings: [{ terrainId, allowanceM: 0 }] });
  const keepIn = (id: string) => path({ keepIn: { kind: "zone", id } });
  const avoid = (id: string) => path({}, { avoidZones: [{ kind: "zone", id }] });
  const at = (kind: "passed" | "entered" | "exited" | "inside", name: string) =>
    path({ events: [{ id: "e", name: "score", phase: "at", condition: { kind, name } }] });

  // each verdict matches the shipped 0.9.0 Python library building the generated chain against this pack.
  it("refuses an id the robot cannot find when it builds the route, and only those", () => {
    activate();
    for (const id of ["bumpLeft", "bumpRight", "depot", " bumpLeft "]) expect(found(cross(id))).toEqual([]);
    for (const id of ["hub", "neutralZone", "keepOut", "redOnly", "gone"]) {
      expect(found(cross(id))).toEqual([["unknown-pack-element", "waypoints.1.crossings.0.terrainId", 1]]);
    }
    for (const id of ["hub", "bumpRight", "neutralZone", "keepOut", "redOnly"]) {
      expect(found(keepIn(id))).toEqual([]);
      expect(found(avoid(id))).toEqual([]);
      expect(found(at("passed", id))).toEqual([]);
    }
    for (const id of ["gone", ""]) {
      expect(found(keepIn(id))).toEqual([["unknown-pack-element", "waypoints.1.keepIn", 1]]);
      expect(found(avoid(id))).toEqual([["unknown-pack-element", "avoidZones.0", undefined]]);
      expect(found(at("passed", id))).toEqual([["unknown-pack-element", "waypoints.1.events.0.condition", 1]]);
    }
    for (const kind of ["entered", "exited", "inside"] as const) {
      for (const id of ["neutralZone", "allianceZone", "redOnly"]) expect(found(at(kind, id))).toEqual([]);
      for (const id of ["hub", "bumpLeft", "keepOut", "gone"]) {
        expect(found(at(kind, id))).toEqual([["unknown-pack-element", "waypoints.1.events.0.condition", 1]]);
      }
    }
    expect(check(cross("hub"))[0].message).toBe('Waypoint 1 crossing 1: "hub" in the active game pack is an obstacle, not terrain.');
    expect(check(cross("bumpLeft2"))[0].message).toBe('Waypoint 1 crossing 1: The active game pack has no terrain "bumpLeft2".');
    expect(check(at("inside", "keepOut"))[0].message).toBe('Waypoint 1: The event command\'s condition inside("keepOut") can never fire. '
      + '"keepOut" in the active game pack is an avoid zone, not a region without an effect.');
  });

  it("blocks the export of a path whose terrain the pack renamed", () => {
    activate();
    const renamed = cross("bumpLeft");
    expect(() => generatePathCode(renamed, "python")).not.toThrow();
    usePackStore.setState({ packs: { p: { id: "p", toml: PACK.replace(/"bumpLeft"/g, '"bumpWest"'), createdAt: 0, updatedAt: 0 } } });
    expect(() => generatePathCode(renamed, "python")).toThrow(PathCheckError);
    expect(drivenPathChecks(renamed, "java", NO_SENSORS, NO_COMMAND_CALLS)[0].message)
      .toBe('Run: Waypoint 1 crossing 1: The active game pack has no terrain "bumpLeft".');
  });

  it("judges no reference with no active pack or one the editor cannot read", () => {
    for (const doc of [cross("gone"), keepIn("gone"), avoid("gone"), at("inside", "gone")]) expect(check(doc)).toEqual([]);
    usePackStore.setState({ packs: { p: { id: "p", toml: "[field\n", createdAt: 0, updatedAt: 0 } }, activePackId: "p" });
    expect(check(cross("gone"))).toEqual([]);
  });

  it("lists an avoid-zone default the pack has no avoid zone for as advice, since the robot only warns", () => {
    activate();
    expect(packDefaultIssues({ enableZones: ["keepOut"], disableZones: ["keepOut"] })).toEqual([]);
    expect(packDefaultIssues({ enableZones: ["neutralZone"], disableZones: ["gone"] }).map((issue) => [issue.id, issue.soft])).toEqual([
      ["pack-default:Avoid:neutralZone", true], ["pack-default:Allow through:gone", true],
    ]);
    expect(check(path({}, { enableZones: ["gone"], disableZones: ["hub"] }))).toEqual([]);
  });
});

describe("rectangles, circles and squares the robot builds", () => {
  const found = (doc: PathProject) => check(doc).map((entry) => [entry.code, entry.path, entry.waypoint]);
  const rect = (minX: number, minY: number, maxX: number, maxY: number) => ({ kind: "rect" as const, minX, minY, maxX, maxY });
  // Region refuses a minimum at or past its maximum and a radius or side that is not positive, as the code prints them (3 decimals).
  it.each([
    ["minimum X past maximum X", rect(6, 0, 0, 8)],
    ["minimum Y past maximum Y", rect(0, 3, 2, 1)],
    ["minimum equal to maximum", rect(1, 0, 1, 8)],
    ["a minimum and maximum that print the same", rect(1.0001, 0, 1.0004, 8)],
  ])("refuses a rectangle with its %s, as a keep-in and as an avoid zone", (_, shape) => {
    expect(found(path({ keepIn: shape }))).toEqual([["invalid-region", "waypoints.1.keepIn", 1]]);
    expect(found(path({}, { avoidZones: [shape] }))).toEqual([["invalid-region", "avoidZones.0", undefined]]);
    expect(() => generatePathCode(path({}, { avoidZones: [shape] }), "java")).toThrow(PathCheckError);
  });

  it("takes the shapes the robot builds and refuses a radius or side that prints as zero", () => {
    expect(found(path({ keepIn: rect(1, 0, 1.001, 8) }))).toEqual([]);
    expect(found(path({ keepIn: { kind: "circle", cx: 3, cy: 3, r: 0.001 } }))).toEqual([]);
    expect(found(path({}, { avoidZones: [{ kind: "square", cx: 3, cy: 3, side: 0.001 }] }))).toEqual([]);
    expect(found(path({ keepIn: { kind: "circle", cx: 3, cy: 3, r: 0.0004 } }))).toEqual([["invalid-region", "waypoints.1.keepIn", 1]]);
    expect(found(path({}, { avoidZones: [{ kind: "circle", cx: 3, cy: 3, r: 0 }, { kind: "square", cx: 3, cy: 3, side: 0.0004 }] })))
      .toEqual([["invalid-region", "avoidZones.0", undefined], ["invalid-region", "avoidZones.1", undefined]]);
  });

  it("names the axis and both values", () => {
    expect(formatQuantityText(check(path({ keepIn: rect(6, 0, 0, 8) }))[0].message, SI_UNITS))
      .toBe("Waypoint 1: Stay within rectangle, its minimum X (6 m) must be less than its maximum X (0 m).");
    expect(formatQuantityText(check(path({}, { avoidZones: [rect(0, 3, 2, 1)] }))[0].message, SI_UNITS))
      .toBe("Avoid zone 1 (rectangle): its minimum Y (3 m) must be less than its maximum Y (1 m).");
  });
});
