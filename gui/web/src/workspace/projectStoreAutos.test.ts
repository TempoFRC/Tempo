import { beforeEach, describe, expect, it, vi } from "vitest";
import { validateAuto } from "../features/autos/validate";
import type { SetlistNode } from "../features/autos/tree";
import {
  AutoMigrationBoundaryError,
  buildAutoDefinitionLookup,
  migrateAuto,
  migrateAutoRecords,
  useProjectStore,
  type AutoProject,
  type PathProject,
} from "./projectStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";

const path = (id: string): PathProject => ({
  id,
  name: id,
  createdAt: 0,
  updatedAt: 0,
  waypoints: [],
  fieldLen: 16.541,
  fieldWid: 8.069,
  maxV: 4.5,
  maxA: 3,
  maxC: 8.1,
});

const setlist = (id: string, root: Extract<SetlistNode, { kind: "group" }>): AutoProject => ({
  id,
  name: id,
  createdAt: 0,
  updatedAt: 0,
  root,
  startPose: null,
  resetOdometry: true,
});

describe("typed Setlist project persistence", () => {
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useRobotStore.setState({
      config: structuredClone(DEFAULT_ROBOT),
      hydrated: true,
    });
  });

  it("migrates every legacy tree kind without changing stable node IDs or order", () => {
    const migrated = migrateAuto({
      id: "auto-a",
      name: "Legacy",
      createdAt: 1,
      updatedAt: 2,
      root: {
        kind: "group",
        id: "root",
        type: "sequential",
        children: [
          { kind: "path", id: "composer-node", pathId: "path-a" },
          { kind: "auto", id: "setlist-node", autoId: "auto-b" },
          { kind: "command", id: "command-node", name: "shoot" },
          { kind: "wait", id: "wait-node", seconds: 0.5 },
        ],
      },
    });

    expect(migrated.root).toEqual({
      kind: "group",
      id: "root",
      type: "sequence",
      children: [
        { kind: "composer", id: "composer-node", composerId: "path-a" },
        { kind: "setlist", id: "setlist-node", setlistId: "auto-b" },
        { kind: "command", id: "command-node", commandId: "shoot" },
        { kind: "wait", id: "wait-node", seconds: 0.5 },
      ],
    });
    expect(migrateAuto(migrated)).toEqual(migrated);
  });

  it("creates deterministic, distinct IDs for repeated legacy pathRefs", () => {
    const migrated = migrateAuto({
      id: "auto-a",
      name: "Legacy",
      createdAt: 1,
      updatedAt: 2,
      pathRefs: ["path-a", "path-a"],
    });
    expect(migrated.root.kind).toBe("group");
    if (migrated.root.kind !== "group") return;
    expect(migrated.root.children.map((node) => node.kind)).toEqual(["composer", "composer"]);
    expect(migrated.root.children.map((node) => node.id)).toEqual([
      "legacy-path-0-path-a",
      "legacy-path-1-path-a",
    ]);
  });

  it("resolves Composer, Setlist, and NamedCommand by registry plus stable ID", () => {
    const composer = path("shared");
    const nested = setlist("shared", { kind: "group", id: "nested-root", type: "sequence", children: [] });
    useProjectStore.setState({ paths: { shared: composer }, autos: { shared: nested } });
    useBindingsStore.setState((state) => ({ bindings: {
      ...state.bindings,
      commands: [{
        id: "shared",
        label: "Shared command",
        effect: { kind: "none" },
        codeRefs: { java: "sharedCommand", python: "shared_command", cpp: "makeSharedCommand" },
        driveOwnership: "none",
      }],
    } }));

    const lookup = buildAutoDefinitionLookup();
    expect(lookup.composer("shared")).toBe(composer);
    expect(lookup.setlist("shared")).toBe(nested);
    expect(lookup.namedCommands.byId.shared.label).toBe("Shared command");
  });

  it("deleting definitions preserves repeated references and exposes dangling diagnostics", () => {
    const root: SetlistNode = {
      kind: "group",
      id: "root",
      type: "sequence",
      children: [
        { kind: "composer", id: "composer-1", composerId: "path-a" },
        { kind: "composer", id: "composer-2", composerId: "path-a" },
        { kind: "setlist", id: "nested-node", setlistId: "nested" },
        { kind: "command", id: "command-node", commandId: "shoot" },
      ],
    };
    const host = setlist("host", root);
    const nested = setlist("nested", { kind: "group", id: "nested-root", type: "sequence", children: [] });
    useProjectStore.setState({ paths: { "path-a": path("path-a") }, autos: { host, nested } });
    useRobotStore.setState((state) => ({ config: {
      ...state.config,
      commands: [{
        id: "shoot",
        label: "Shoot",
        effect: { kind: "none" },
        codeRefs: { java: "shoot", python: "shoot", cpp: "makeShoot" },
        driveOwnership: "none",
      }],
    } }));

    useProjectStore.getState().deletePath("path-a");
    useProjectStore.getState().deleteAuto("nested");
    useRobotStore.getState().setRobot((config) => ({ ...config, commands: [] }));

    expect(useProjectStore.getState().autos.host.root).toEqual(root);
    const lookup = buildAutoDefinitionLookup();
    const issues = validateAuto(root, {
      hostSetlistId: "host",
      composerRoute: () => undefined,
      setlistRoot: (id) => lookup.setlist(id)?.root,
      namedCommands: lookup.namedCommands,
      language: "java",
    });
    expect(issues.map((issue) => issue.code)).toEqual(expect.arrayContaining([
      "missing_composer",
      "missing_setlist",
      "missing_command",
    ]));
  });

  it("loads a stored conductor step as an unresolved command step in its place", () => {
    const migrated = migrateAuto({
      id: "auto-a",
      name: "Stored",
      createdAt: 1,
      updatedAt: 2,
      root: {
        kind: "group",
        id: "root",
        type: "sequence",
        children: [
          { kind: "composer", id: "composer-node", composerId: "path-a" },
          { kind: "conductor", id: "reactive-node", conductorId: "fsm-collect" },
          { kind: "group", id: "together", type: "parallel", children: [
            { kind: "conductor", id: "nested-reactive", conductorId: "fsm-score" },
            { kind: "wait", id: "wait-node", seconds: 0.5 },
          ] },
        ],
      },
    });

    expect(migrated.root).toEqual({
      kind: "group",
      id: "root",
      type: "sequence",
      children: [
        { kind: "composer", id: "composer-node", composerId: "path-a" },
        { kind: "command", id: "reactive-node", commandId: "fsm-collect" },
        { kind: "group", id: "together", type: "parallel", children: [
          { kind: "command", id: "nested-reactive", commandId: "fsm-score" },
          { kind: "wait", id: "wait-node", seconds: 0.5 },
        ] },
      ],
    });
    expect(migrateAuto(migrated)).toEqual(migrated);

    useProjectStore.setState({ paths: { "path-a": path("path-a") }, autos: { [migrated.id]: migrated } });
    const lookup = buildAutoDefinitionLookup();
    const issues = validateAuto(migrated.root, {
      hostSetlistId: migrated.id,
      composerRoute: () => undefined,
      setlistRoot: (id) => lookup.setlist(id)?.root,
      namedCommands: lookup.namedCommands,
      language: "java",
    });
    expect(issues.filter((issue) => issue.code === "missing_command").map((issue) => issue.nodeId).sort())
      .toEqual(["nested-reactive", "reactive-node"]);
  });

  it("hydration rewrites a stored conductor step once as a command step", async () => {
    localStorage.setItem("tempo.autos.v2", JSON.stringify({
      host: {
        id: "host", name: "Host", createdAt: 1, updatedAt: 2,
        root: { kind: "group", id: "root", type: "sequence", children: [
          { kind: "conductor", id: "reactive-node", conductorId: "fsm-collect" },
        ] },
      },
    }));
    await useProjectStore.getState().hydrate();
    expect(useProjectStore.getState().autos.host.root.children).toEqual([
      { kind: "command", id: "reactive-node", commandId: "fsm-collect" },
    ]);
    expect(localStorage.getItem("tempo.autos.v2")).not.toContain("conductor");
  });

  it("persists a legacy tree once and leaves the current form idempotent", async () => {
    localStorage.setItem("tempo.paths.v2", JSON.stringify({ "path-a": path("path-a") }));
    localStorage.setItem("tempo.autos.v2", JSON.stringify({
      host: {
        id: "host",
        name: "Host",
        createdAt: 1,
        updatedAt: 2,
        root: { kind: "group", id: "root", type: "sequential", children: [
          { kind: "path", id: "composer-node", pathId: "path-a" },
        ] },
      },
    }));
    const setItem = vi.spyOn(Storage.prototype, "setItem");

    await useProjectStore.getState().hydrate();
    expect(setItem.mock.calls.filter(([key]) => key === "tempo.autos.v2")).toHaveLength(1);
    const persisted = localStorage.getItem("tempo.autos.v2");

    useProjectStore.setState(useProjectStore.getInitialState(), true);
    setItem.mockClear();
    await useProjectStore.getState().hydrate();
    expect(localStorage.getItem("tempo.autos.v2")).toBe(persisted);
    expect(setItem.mock.calls.filter(([key]) => key === "tempo.autos.v2")).toHaveLength(0);
  });

  it("rejects accessor and prototype-polluted trees before recursive migration", () => {
    const accessorRoot = { id: "root", type: "sequence", children: [] } as Record<string, unknown>;
    Object.defineProperty(accessorRoot, "kind", { enumerable: true, get: () => { throw new Error("executed"); } });
    expect(() => migrateAuto({
      id: "host", name: "Host", createdAt: 0, updatedAt: 0, root: accessorRoot,
    })).toThrow(AutoMigrationBoundaryError);

    const pollutedRoot = Object.create({ injected: true }) as Record<string, unknown>;
    Object.assign(pollutedRoot, { kind: "group", id: "root", type: "sequence", children: [] });
    expect(() => migrateAuto({
      id: "host", name: "Host", createdAt: 0, updatedAt: 0, root: pollutedRoot,
    })).toThrow(/prototype/i);
  });

  it("rejects Setlist registry keys that diverge from stable definition IDs", () => {
    const definition = setlist("inner-id", { kind: "group", id: "root", type: "sequence", children: [] });
    expect(() => migrateAutoRecords({ "outer-id": definition })).toThrow(/outer-id.*inner-id/i);
  });
});
