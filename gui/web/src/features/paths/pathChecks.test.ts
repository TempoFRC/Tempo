import { describe, expect, it } from "vitest";
import type { PathProject } from "../../workspace/projectStore";
import type { Waypoint } from "./pathEditorStore";
import { NO_COMMAND_CALLS, buildCommandCallMap } from "../bindings/extensionResolve";
import { NO_SENSORS } from "../bindings/sensorLookup";
import { PathCheckError, drivenPathChecks, pathChecks } from "./pathChecks";
import { generatePathCode } from "../../code/codegen";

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
