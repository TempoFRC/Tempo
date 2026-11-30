import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type NormalizedNamedCommand } from "../robot/robotStore";
import { migrateWorkspaceBindings } from "./migration";
import { EMPTY_WORKSPACE_BINDINGS, parseWorkspaceBindings } from "./bindingsModel";

const command: NormalizedNamedCommand = {
  id: "command", label: "Launch", effect: { kind: "none" },
  codeRefs: { java: "launch", python: "launch", cpp: "makeLaunch" }, driveOwnership: "none",
};

describe("workspace bindings migration", () => {
  it("promotes commands only when the registry is absent", () => {
    const robot = { ...DEFAULT_ROBOT, commands: [command] };
    const promoted = migrateWorkspaceBindings(undefined, robot);
    expect(promoted.bindings.commands).toEqual([command]);
    expect(promoted.bindings.sensors).toEqual([]);
    expect(promoted.changed).toBe(true);
    const stored = migrateWorkspaceBindings(EMPTY_WORKSPACE_BINDINGS, robot);
    expect(stored.bindings.commands).toEqual([]);
    expect(stored.changed).toBe(false);
  });

  it("fills missing legacy command fields from the stored command name", () => {
    const legacy = { id: "legacy", name: "intake", effect: { kind: "none" as const } };
    const result = migrateWorkspaceBindings(undefined, { ...DEFAULT_ROBOT, commands: [legacy] });
    expect(result.bindings.commands).toEqual([{
      id: "legacy", label: "intake", name: "intake", effect: { kind: "none" },
      codeRefs: { java: "intake", python: "intake", cpp: "" }, driveOwnership: "unknown",
    }]);
  });

  it("preserves legacy path command aliases independently of renamed labels", () => {
    const legacy = { ...command, name: "oldLaunch", label: "Renamed launch" };
    const first = migrateWorkspaceBindings(undefined, { ...DEFAULT_ROBOT, commands: [legacy] });
    expect(first.bindings.commands[0]).toEqual(legacy);
    expect(parseWorkspaceBindings(first.bindings).commands[0].name).toBe("oldLaunch");
  });

  it("reads stored sensors, keeping fields it does not know", () => {
    const legacy = { documentId: "auto", sensorId: "ready", predicate: "robot.isReady()", unverified: true as const };
    const stored = {
      version: 1, commands: [command],
      sensors: [
        { id: "ready", label: "Ready", codeRefs: { java: "isReady", python: "is_ready", cpp: "isReady", kotlin: "isReady" }, legacy },
        { id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "", cpp: "" }, color: "#00aa00" },
      ],
    };
    const parsed = parseWorkspaceBindings(stored);
    expect(parsed).toEqual(stored);
    expect(migrateWorkspaceBindings(stored, DEFAULT_ROBOT)).toEqual({ bindings: stored, changed: false });
    expect(parseWorkspaceBindings(JSON.parse(JSON.stringify(parsed)))).toEqual(stored);
  });

  it("repairs or skips stored sensors a build without Sensors would have loaded", () => {
    const stored = {
      version: 1, commands: [command],
      sensors: [
        { id: "sensor", label: "Ready", codeRefs: { java: "isReady", python: "", cpp: "" } },
        { id: "sensor", label: "Duplicate ID", codeRefs: { java: "", python: "", cpp: "" } },
        { id: "", label: 7 },
        "not a sensor",
        { id: "partial", label: "Partial", codeRefs: { java: "partial", python: 4 } },
        { id: "legacy", label: "Legacy", codeRefs: { java: "", python: "", cpp: "" },
          legacy: { documentId: "auto", sensorId: "sensor", predicate: "robot::isReady", unverified: false } },
      ],
    };
    expect(parseWorkspaceBindings(stored).sensors).toEqual([
      { id: "sensor", label: "Ready", codeRefs: { java: "isReady", python: "", cpp: "" } },
      { id: "partial", label: "Partial", codeRefs: { java: "partial", python: "", cpp: "" } },
      { id: "legacy", label: "Legacy", codeRefs: { java: "", python: "", cpp: "" } },
    ]);
    expect(parseWorkspaceBindings({ version: 1, commands: [], sensors: "not a list" }).sensors).toEqual([]);
    expect(parseWorkspaceBindings({ version: 1, commands: [] }).sensors).toEqual([]);
  });

  it("trims a stored sensor id, the way paths look it up, and keeps the first of two that trim alike", () => {
    const refs = { java: "", python: "", cpp: "" };
    const parsed = parseWorkspaceBindings({ version: 1, commands: [], sensors: [
      { id: " ready ", label: "Ready", codeRefs: refs },
      { id: "ready", label: "Also ready", codeRefs: refs },
      { id: "\tfull", label: "Hopper full", codeRefs: refs },
      { id: "   ", label: "Blank", codeRefs: refs },
    ] });
    expect(parsed.sensors).toEqual([
      { id: "ready", label: "Ready", codeRefs: refs },
      { id: "full", label: "Hopper full", codeRefs: refs },
    ]);
  });

  it("does not mutate any caller-owned data", () => {
    const registry = structuredClone(EMPTY_WORKSPACE_BINDINGS), robot = { ...DEFAULT_ROBOT, commands: [command] };
    const before = JSON.stringify({ registry, robot });
    migrateWorkspaceBindings(registry, robot);
    migrateWorkspaceBindings(undefined, robot);
    expect(JSON.stringify({ registry, robot })).toBe(before);
  });

  it("rejects duplicates, unsupported versions and a missing command list", () => {
    expect(() => parseWorkspaceBindings({ ...EMPTY_WORKSPACE_BINDINGS, commands: [command, command] })).toThrow("duplicate ID");
    expect(() => parseWorkspaceBindings({ ...EMPTY_WORKSPACE_BINDINGS, version: 2 })).toThrow("Unsupported");
    expect(() => parseWorkspaceBindings({ version: 1, sensors: [] })).toThrow("commands must be a list");
    expect(() => migrateWorkspaceBindings(null, DEFAULT_ROBOT)).toThrow();
  });

  it("rejects getters, unsafe prototypes, nonfinite data and cyclic data", () => {
    let invoked = false;
    const getter = Object.defineProperty({}, "version", { enumerable: true, get: () => { invoked = true; return 1; } });
    expect(() => parseWorkspaceBindings(getter)).toThrow("accessor");
    expect(invoked).toBe(false);
    expect(() => parseWorkspaceBindings(Object.create({ version: 1 }))).toThrow("prototype");
    expect(() => parseWorkspaceBindings({ ...EMPTY_WORKSPACE_BINDINGS, bad: Infinity })).toThrow();
    const cyclic: Record<string, unknown> = {}; cyclic.self = cyclic;
    expect(() => parseWorkspaceBindings(cyclic)).toThrow("depth");
  });

  it("rejects invalid effect targets", () => {
    expect(() => parseWorkspaceBindings({ ...EMPTY_WORKSPACE_BINDINGS, commands: [{ ...command, effect: { kind: "set", target: { inline: { frontM: -1, backM: 0, leftM: 0, rightM: 0 } } } }] })).toThrow("extension");
  });
});
