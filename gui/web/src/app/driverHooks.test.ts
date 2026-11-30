import { beforeEach } from "vitest";
import { installDriverHooks } from "./driverHooks";
import { useProjectStore } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import type { PlannerService } from "../planner/types";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { parseWorkspaceBindings } from "../features/bindings/bindingsModel";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../features/robot/robotStore";
import type { AutoProject, PathProject } from "../workspace/projectStore";

const fakePlanner = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
} as unknown as PlannerService;

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  installDriverHooks(fakePlanner);
});

test("createFolder and moveToFolder reach paths and autos", () => {
  const driver = (window as any).__tempoEditor;
  const pathId = driver.createPath("Driver Path");
  const autoId = useProjectStore.getState().newAuto("Driver Auto").id;
  const member = { paths: () => useProjectStore.getState().paths[pathId].folder,
    autos: () => useProjectStore.getState().autos[autoId].folder };

  for (const [section, id] of [["paths", pathId], ["autos", autoId]] as const) {
    driver.createFolder(section, "Qualification");
    driver.moveToFolder(section, id, "Qualification");
    expect(useProjectStore.getState().folders[section]).toEqual(["Qualification"]);
    expect(member[section]()).toBe("Qualification");
    driver.moveToFolder(section, id, null);
    expect(member[section]()).toBeNull();
  }
});

test("createPath adds a project and reports the count", () => {
  const before = (window as any).__tempoEditor.projectCount;
  const id = (window as any).__tempoEditor.createPath("Driver Path");
  expect((window as any).__tempoEditor.projectCount).toBe(before + 1);
  expect(useProjectStore.getState().paths[id].name).toBe("Driver Path");
});

test("addWaypointAt adds to the editor store and waypointCount reflects it", () => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  (window as any).__tempoEditor.selectTool("add"); // no-op; canvas is direct-manipulation
  (window as any).__tempoEditor.addWaypointAt(2, 3);
  (window as any).__tempoEditor.addWaypointAt(8, 6);
  expect((window as any).__tempoEditor.waypointCount).toBe(2);
});

test("addRotTarget + rotTargetCount, insertWaypoint hooks drive the store", () => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  (window as any).__tempoEditor.addWaypointAt(0, 0);
  (window as any).__tempoEditor.addWaypointAt(4, 0);
  (window as any).__tempoEditor.insertWaypoint(0, 2, 0);
  expect((window as any).__tempoEditor.waypointCount).toBe(3);
  expect((window as any).__tempoEditor.setTangent).toBeUndefined(); // there is no tangent handle to drive
  (window as any).__tempoEditor.addRotTarget(1, 0.5, 90);
  expect((window as any).__tempoEditor.rotTargetCount).toBe(1);
});

test("command hooks drive the store", () => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  (window as any).__tempoEditor.addWaypointAt(0, 0);
  (window as any).__tempoEditor.addWaypointAt(4, 0);
  (window as any).__tempoEditor.addEvent(1, "scoreHigh", "after");
  expect((window as any).__tempoEditor.eventCount(1)).toBe(1);
  expect(useEditorStore.getState().waypoints[1].events![0]).toMatchObject({ name: "scoreHigh", phase: "after" });
  (window as any).__tempoEditor.setFailCase(1, 2, "backUp");
  expect(useEditorStore.getState().waypoints[1].failCase).toEqual({ timeoutSec: 2, command: "backUp" });
  (window as any).__tempoEditor.setUntil(1, "hopper.full");
  expect(useEditorStore.getState().waypoints[1].until).toBe("hopper.full");
});

import { usePackStore } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";

test("auto hooks: firstAutoId, openAuto, addPath, addWait, nodeCount, exportJson, genCode", () => {
  // seed a project store with the default auto + path
  useProjectStore.setState({
    paths: {
      "depot-run": {
        id: "depot-run", name: "Depot Run", createdAt: 0, updatedAt: 0,
        waypoints: [
          { x: 1.55, y: 6.70, heading: { fixedRad: 0 } },
          { x: 3.45, y: 6.65, heading: { fixedRad: 0 } },
          { x: 4.70, y: 5.05, heading: { fixedRad: -0.70 } },
        ],
        fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
      },
    },
    autos: {
      "depot-sweep": {
        id: "depot-sweep", name: "Depot Sweep", createdAt: 0, updatedAt: 0,
        root: { kind: "group", id: "node-seed-root", type: "sequential", children: [] },
        startPose: null, resetOdometry: true,
      },
    },
    hydrated: true,
  } as any, true);

  const autoId = (window as any).__tempoEditor.firstAutoId();
  expect(autoId).toBe("depot-sweep");

  useAutoEditorStore.getState().loadAuto(autoId);
  expect((window as any).__tempoEditor.autoNodeCount()).toBe(1); // root group only

  (window as any).__tempoEditor.autoAddPath("depot-run");
  (window as any).__tempoEditor.autoAddWait(0.5);
  expect((window as any).__tempoEditor.autoNodeCount()).toBeGreaterThanOrEqual(3);

  const generated = (window as any).__tempoEditor.autoGenCode("java");
  expect(generated.ok).toBe(true);
  expect(generated.value.source).toContain('Setlist depotSweep = Setlist.named("Depot Sweep")');
  expect(generated.value.source).toContain(".drive(depotRun)");
  expect(generated.value.source).toContain(".wait(Seconds.of(0.5))");
});

const route = (id: string, name: string, x0: number, x1: number): PathProject => ({
  id, name, createdAt: 1, updatedAt: 2,
  waypoints: [
    { x: x0, y: 4, heading: { fixedRad: 0 } },
    { x: x1, y: 4, heading: { fixedRad: 0 } },
  ],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 3.5, maxA: 4, maxC: 5,
});

function configuredRobot(): RobotConfig {
  const config = structuredClone(DEFAULT_ROBOT) as RobotConfig;
  config.commands = [{
    id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none",
    codeRefs: { java: "shootCommand", python: "shoot_command", cpp: "makeShootCommand" },
  }];
  return config;
}

function seedTypedDriverProject(config = configuredRobot()): AutoProject {
  const nested: AutoProject = {
    id: "nested-setlist", name: "Nested Finish", createdAt: 1, updatedAt: 2, semanticRevision: 4,
    root: { kind: "group", id: "nested-root", type: "sequence", children: [
      { kind: "composer", id: "nested-route", composerId: "finish-route" },
    ] },
  };
  const project: AutoProject = {
    id: "match-auto", name: "Match Auto", createdAt: 1, updatedAt: 2, semanticRevision: 7,
    root: { kind: "group", id: "match-root", type: "sequence", children: [
      { kind: "composer", id: "opening", composerId: "opening-route" },
      { kind: "setlist", id: "nested", setlistId: nested.id },
      { kind: "command", id: "shoot-command", commandId: "shoot" },
    ] },
  };
  useProjectStore.setState({
    paths: {
      "opening-route": route("opening-route", "Opening Route", 1, 2),
      "finish-route": route("finish-route", "Finish Route", 2, 3),
    },
    autos: { [project.id]: project, [nested.id]: nested },
    hydrated: true,
  });
  useRobotStore.setState({ config, hydrated: true });
  useBindingsStore.getState().replaceAll(parseWorkspaceBindings({ version: 1, commands: config.commands ?? [], sensors: [] }));
  useAutoEditorStore.setState({ auto: structuredClone(project), semanticRevision: 7, dirty: false });
  return project;
}

test("autoGenCode emits the complete typed project closure in dependency order", () => {
  seedTypedDriverProject();
  const forbidden = ["Auto", "Factory"].join("");
  for (const language of ["java", "python", "cpp"] as const) {
    const generated = (window as any).__tempoEditor.autoGenCode(language);
    expect(generated.ok).toBe(true);
    const source = generated.value.source as string;
    const composerAt = source.indexOf(language === "python" ? "# Composer:" : "// Composer:");
    const nestedAt = source.indexOf(language === "python" ? '# Setlist: "Nested Finish"' : '// Setlist: "Nested Finish"');
    const rootAt = source.indexOf(language === "python" ? '# Setlist: "Match Auto"' : '// Setlist: "Match Auto"');
    expect(composerAt).toBeGreaterThanOrEqual(0);
    expect(nestedAt).toBeGreaterThan(composerAt);
    expect(rootAt).toBeGreaterThan(nestedAt);
    expect(source).toContain(language === "java" ? ".then(shootCommand)"
      : language === "python" ? ".then(shoot_command)" : "makeShootCommand()");
    expect(source).not.toContain(forbidden);
  }
});

test("autoGenCode propagates structured failures without partial fallback source", () => {
  seedTypedDriverProject();
  useProjectStore.setState((state) => ({ paths: { ...state.paths, "opening-route": undefined } as never }));
  const missing = (window as any).__tempoEditor.autoGenCode("java");
  expect(missing.ok).toBe(false);
  expect(missing.issues.some((issue: { code: string }) => issue.code === "missing_composer")).toBe(true);
  expect("value" in missing).toBe(false);

  const broken = configuredRobot();
  // a blank code name is spelled from the command's name on load; a reserved word still cannot be written.
  broken.commands![0].codeRefs!.java = "class";
  seedTypedDriverProject(broken);
  const invalidBinding = (window as any).__tempoEditor.autoGenCode("java");
  expect(invalidBinding.ok).toBe(false);
  expect(invalidBinding.issues.some((issue: { language?: string }) => issue.language === "java")).toBe(true);
  expect("value" in invalidBinding).toBe(false);

  const unsupported = (window as any).__tempoEditor.autoGenCode("kotlin");
  expect(unsupported).toEqual({
    ok: false,
    issues: [{
      code: "unsupported_language", severity: "blocking", ownerId: "match-auto",
      path: "language", message: "Unsupported code generation language 'kotlin'.",
    }],
  });
});

test("autoGenCode revision keys invalidate stale typed output", () => {
  const project = seedTypedDriverProject();
  const first = (window as any).__tempoEditor.autoGenCode("java");
  expect(first.ok).toBe(true);
  expect(first.value.revisionKey).toContain("setlist:match-auto:7");

  const revised = { ...project, semanticRevision: 8 };
  useProjectStore.setState((state) => ({ autos: { ...state.autos, [revised.id]: revised } }));
  useAutoEditorStore.setState({ auto: revised, semanticRevision: 8 });
  const current = (window as any).__tempoEditor.autoGenCode("java");
  expect(current.ok).toBe(true);
  expect(current.value.revisionKey).toContain("setlist:match-auto:8");
  expect(current.value.revisionKey).not.toBe(first.value.revisionKey);
});

test("pack hooks: open a pack, add a rect, export TOML", () => {
  usePackStore.setState({ packs: {}, activePackId: null, hydrated: true });
  const p = usePackStore.getState().newPack("E2E Pack");
  (window as any).__tempoEditor.openPack(p.id);
  usePackEditorStore.getState().load(usePackStore.getState().packs[p.id]);
  (window as any).__tempoEditor.packAddRect(1, 1, 3, 3);
  expect((window as any).__tempoEditor.packExportToml()).toContain("[[obstacles]]");
});

test("pathGenCode returns Composer code", () => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  (window as any).__tempoEditor.selectTool("add");
  (window as any).__tempoEditor.addWaypointAt(2, 2);
  (window as any).__tempoEditor.addWaypointAt(8, 6.5);
  const code = (window as any).__tempoEditor.pathGenCode("java");
  expect(code).toContain("Composer path = Composer\n    .startAt(");
  expect(code).not.toContain(["Tempo", "Path"].join(""));
  expect(code).not.toContain(["Auto", "Factory"].join(""));
  expect(code).not.toMatch(/\.build\(\)/);
});

test("packDerivedRedCount reads the derived preview", () => {
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  expect((window as any).__tempoEditor.packDerivedRedCount()).toBe(0);
  usePackEditorStore.getState().setDerived({ length: 16, width: 8, shapes: [{ cat: "obstacle", id: "x", alliance: "Red", shape: { kind: "rect", min: [0,0], max: [1,1] } }] }, "");
  expect((window as any).__tempoEditor.packDerivedRedCount()).toBe(1);
});
