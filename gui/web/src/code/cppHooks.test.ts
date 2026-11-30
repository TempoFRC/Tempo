import { QuantityError } from "../units/measurements";
// a path hook in C++ passes its command's handle (cppCommandHandles), the name
// the command's drive commands pass, and reading the code back names the
// command by the alias the hook stores. A hook linked to no command may not
// take a name C++ gives a command or a sensor.
import { describe, expect, it } from "vitest";
import { buildCommandCallMap } from "../features/bindings/extensionResolve";
import { NO_SENSORS } from "../features/bindings/sensorLookup";
import { pathChecks } from "../features/paths/pathChecks";
import type { NamedCommand } from "../features/robot/robotStore";
import type { PathProject } from "../workspace/projectStore";
import { generatePathSource } from "./codegen";
import { authoredRegion } from "./emit";
import { parsePathCode } from "./lowerComposer";
import { DEPOT_RUN } from "./testFixtures";

const command = (id: string, label: string, refs: Partial<NamedCommand["codeRefs"]> = {}): NamedCommand => ({
  id, label, effect: { kind: "none" }, driveOwnership: "none",
  codeRefs: { java: `${id}Command`, python: `${id}_command`, cpp: `make${id}`, ...refs },
});
const CALLS = buildCommandCallMap([command("Spin", "Spin up"), command("Intake", "Intake"), command("Stow", "stow", { cpp: "stow" })]);

/** Depot Run with hooks on its first leg that run each of `events`, and a fallback command when `failCase` is given. */
const withHooks = (events: string[], failCase?: string, name = DEPOT_RUN.name): PathProject => ({
  ...structuredClone(DEPOT_RUN), name,
  waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => index !== 1 ? { ...waypoint } : {
    ...waypoint, events: events.map((alias, n) => ({ id: `e${n}`, name: alias, phase: "during" as const })),
    ...(failCase ? { failCase: { timeoutSec: 2, command: failCase } } : {}),
  }),
});

const cppText = (path: PathProject) => authoredRegion(generatePathSource(path, "cpp", undefined, CALLS).regions).text;
const read = (text: string, current: PathProject) => {
  const parsed = parsePathCode(text, "cpp", { current, effects: new Map(), calls: CALLS });
  if (!parsed.ok) throw new QuantityError(parsed.message);
  return parsed.doc.waypoints[1];
};

describe("a C++ path hook", () => {
  it("passes its command's handle, which is the alias when the alias is a C++ name no earlier command holds", () => {
    const source = cppText(withHooks(["Spin up", "Intake", "stow", "unlinked"], "Spin up"));
    for (const handle of ["spinUp", "Intake", "stow2", "unlinked"]) expect(source).toContain(`.run(0, 1, ${handle})`);
    expect(source).toContain(".run_on_failure(spinUp)");
  });

  it("writes the command's code name in Java and Python, and refuses an unlinked hook that is not a name", () => {
    const names = { java: ["SpinCommand", "StowCommand"], python: ["Spin_command", "Stow_command"] };
    for (const lang of ["java", "python"] as const) {
      const source = generatePathSource(withHooks(["Spin up", "stow", "unlinked"]), lang, undefined, CALLS).source;
      for (const name of [...names[lang], "unlinked"]) expect(source).toContain(`.run(0, 1, ${name})`);
      expect(() => generatePathSource(withHooks(["Spin down"]), lang, undefined, CALLS)).toThrow("Unsafe event command identifier 'Spin down'");
    }
  });

  it("reads a Java or Python code name back as its command's alias", () => {
    for (const lang of ["java", "python"] as const) {
      const path = withHooks(["Spin up", "stow", "unlinked"], "Spin up");
      const parsed = parsePathCode(authoredRegion(generatePathSource(path, lang, undefined, CALLS).regions).text, lang, { current: path, effects: new Map(), calls: CALLS });
      if (!parsed.ok) throw new QuantityError(parsed.message);
      expect(parsed.doc.waypoints[1].events?.map((event) => event.name)).toEqual(["Spin up", "stow", "unlinked"]);
      expect(parsed.doc.waypoints[1].failCase?.command).toBe("Spin up");
    }
  });

  it("keeps the path's own variable apart from the handles its hooks pass, in C++ alone", () => {
    const methods = buildCommandCallMap([command("Spin", "Spin up", { java: "spinUp()" })]);
    const path = withHooks(["Spin up"], undefined, "Spin up");
    expect(generatePathSource(path, "java", undefined, methods).source).toMatch(/^Composer spinUp = [^]*\.run\(0, 1, spinUp\(\)\)/);
    expect(generatePathSource(path, "cpp", undefined, methods).source).toMatch(/^auto spinUp_2 = [^]*\.run\(0, 1, spinUp\)/);
  });

  it("reads a handle back as its command's alias", () => {
    const path = withHooks(["Spin up", "stow", "Intake"], "Spin up");
    const waypoint = read(cppText(path), withHooks([]));
    expect(waypoint.events?.map((event) => event.name)).toEqual(["Spin up", "stow", "Intake"]);
    expect(waypoint.failCase?.command).toBe("Spin up");
  });

  it("refuses a hook linked to no command whose name C++ gives a command or a sensor, naming both, in C++ alone", () => {
    const sensors = [{ id: "note", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } }];
    const calls = buildCommandCallMap([command("Spin", "Spin up"), command("Intake", "Intake", { cpp: "makeIntake" })], sensors);
    const refusal = (events: string[], failCase?: string) => pathChecks(withHooks(events, failCase), "cpp", NO_SENSORS, calls)
      .map(({ code, language, message }) => ({ code, language, message }));
    const refused = (message: string) => [{ code: "cpp-name-conflict", language: "cpp", message }];
    expect(refusal(["spinUp"])).toEqual(refused(
      "Waypoint 1: The event command 'spinUp' is not a command in Commands, and it is the name C++ passes Spin up by. Pick Spin up for it, or rename it."));
    expect(refusal(["makeIntake"])).toEqual(refused(
      "Waypoint 1: The event command 'makeIntake' is not a command in Commands, and it is the C++ factory of Intake. Rename it."));
    expect(refusal(["hasNote"])).toEqual(refused(
      "Waypoint 1: The event command 'hasNote' is not a command in Commands, and it is the C++ name of the sensor Has note. Rename it."));
    expect(refusal([], "spinUp")).toEqual(refused(
      "Waypoint 1: The fail-case command 'spinUp' is not a command in Commands, and it is the name C++ passes Spin up by. Pick Spin up for it, or rename it."));
    // the hook linked to Spin up, a name no command or sensor holds, and a typed name that is a command's own alias pass.
    expect(refusal(["Spin up", "unlinked", "Intake"])).toEqual([]);
    expect(() => generatePathSource(withHooks(["spinUp"]), "cpp", undefined, calls)).toThrow("is the name C++ passes Spin up by");
    // Java and Python write the typed name as a name of its own, and the editor treats the hook as running no command.
    for (const lang of ["java", "python"] as const) {
      expect(pathChecks(withHooks(["spinUp"]), lang, NO_SENSORS, calls)).toEqual([]);
      expect(generatePathSource(withHooks(["spinUp"]), lang, undefined, calls).source).toContain(lang === "java" ? ".run(0, 1, spinUp)" : ".run(0, 1, spinUp)");
    }
  });

  it("reads a handle typed into C++ code back as its command, whatever the hook stored", () => {
    const text = cppText(withHooks(["Spin up"], "Spin up"));
    const waypoint = read(text, withHooks(["spinUp"], "spinUp"));
    expect(waypoint.events?.map((event) => event.name)).toEqual(["Spin up"]);
    expect(waypoint.failCase?.command).toBe("Spin up");
  });
});
