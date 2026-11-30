import { quantizeDocument } from "../../units/documentPrecision";
import { beforeEach } from "vitest";
import { useEditorStore, currentEditorPlanStamp, downsamplePlan, type RotTarget, type Heading } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import type { PlanResult } from "../../planner/types";

const reset = () => {
  localStorage.clear();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
};
beforeEach(reset);

test("addWaypoint appends and marks dirty", () => {
  useEditorStore.getState().addWaypoint(1, 2);
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(1);
  expect(s.waypoints[0]).toMatchObject({ x: 1, y: 2, heading: { fixedRad: 0 } });
  expect(s.dirty).toBe(true);
});

test("clearWaypoints empties and resets selection", () => {
  const st = useEditorStore.getState();
  st.addWaypoint(1, 2); st.select(0); st.clearWaypoints();
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(0);
  expect(s.selected).toBeNull();
});

test("setScreen switches view", () => {
  useEditorStore.getState().setScreen({ view: "path", id: "p1" });
  expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "p1" });
});

test("markClean clears the dirty flag", () => {
  useEditorStore.getState().addWaypoint(0, 0);
  useEditorStore.getState().markClean();
  expect(useEditorStore.getState().dirty).toBe(false);
});

const sampleProject: PathProject = {
  id: "p1", name: "P1", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 1, heading: "any" }, { x: 5, y: 4, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
};

test("loadProject seeds waypoints, field dims, constraints and resets edit state", () => {
  useEditorStore.getState().loadProject(sampleProject);
  const s = useEditorStore.getState();
  expect(s.pathId).toBe("p1");
  expect(s.waypoints).toHaveLength(2);
  expect(s.fieldLen).toBeCloseTo(16.541);
  expect(s.maxV).toBe(4.5);
  expect(s.dirty).toBe(false);
  expect(s.selected).toBeNull();
});

test("moveWaypoint updates coords and marks dirty", () => {
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().moveWaypoint(1, 9, 9);
  const s = useEditorStore.getState();
  expect(s.waypoints[1]).toMatchObject({ x: 9, y: 9 });
  expect(s.dirty).toBe(true);
});

test("deleteWaypoint removes and fixes selection", () => {
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().select(1);
  useEditorStore.getState().deleteWaypoint(1);
  const s = useEditorStore.getState();
  expect(s.waypoints).toHaveLength(1);
  expect(s.selected).toBeNull();
});

test("saveProject stores a snapshot decoupled from later edits", () => {
  useProjectStore.setState({ paths: { p1: sampleProject }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().saveProject();
  const savedArray = useProjectStore.getState().paths.p1.waypoints;
  useEditorStore.getState().moveWaypoint(0, 99, 99); // mutate live editor state after save
  expect(savedArray[0].x).not.toBe(99); // saved snapshot is untouched
});

test("saveProject writes waypoints + thumb back to the project store and clears dirty", () => {
  useProjectStore.setState({ paths: { p1: sampleProject }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().moveWaypoint(0, 2, 2);
  useEditorStore.getState().setPlan({ samples: new Float64Array([0,0,0,0,0, 1,1,1,0,2]), stride: 5, count: 2, duration: 1 });
  useEditorStore.getState().setPlanStamp(currentEditorPlanStamp());
  useEditorStore.getState().saveProject();
  const saved = useProjectStore.getState().paths.p1;
  expect(saved.waypoints[0]).toMatchObject({ x: 2, y: 2 });
  expect(saved.thumb?.samples.length).toBeGreaterThan(0);
  expect(useEditorStore.getState().dirty).toBe(false);
});

test("downsamplePlan keeps stride-5 layout and caps points", () => {
  const plan: PlanResult = { samples: new Float64Array(5 * 100).map((_, i) => i), stride: 5, count: 100, duration: 1 };
  const out = downsamplePlan(plan, 10);
  expect(out.length % 5).toBe(0);
  expect(out.length).toBeLessThanOrEqual(5 * 10);
  expect(out.slice(0, 5)).toEqual(Array.from(plan.samples.slice(0, 5)));
  expect(out.slice(-5)).toEqual(Array.from(plan.samples.slice(-5)));
});

test("saving before a new plan finishes discards the previous route thumbnail", () => {
  useProjectStore.setState({ paths: { p1: sampleProject }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().setPlan({ samples: new Float64Array([0,1,1,0,0, 1,5,4,0,2]), stride: 5, count: 2, duration: 1 });
  useEditorStore.getState().setPlanStamp(currentEditorPlanStamp());
  useEditorStore.getState().moveWaypoint(1, 9, 9);
  useEditorStore.getState().saveProject();
  expect(useProjectStore.getState().paths.p1.thumb).toBeNull();
});

test.each(["event", "command effect", "named extension", "facing target"] as const)(
  "saving after a %s edit discards a plan made from the previous inputs", (changed) => {
    const extension = { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 };
    useRobotStore.setState((state) => ({ config: { ...state.config,
      extensions: [{ id: "intake", name: "Intake", extension }],
    } }));
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "deploy", label: "Deploy", driveOwnership: "none", codeRefs: { java: "deploy", python: "deploy", cpp: "deploy" },
      effect: { kind: "set", target: { ref: "intake" } },
    }] } });
    const path: PathProject = { ...sampleProject,
      waypoints: [sampleProject.waypoints[0], { ...sampleProject.waypoints[1],
        events: changed === "event" ? [] : [{ id: "deploy-event", name: "Deploy", phase: "before" }],
      }],
      rotTargets: [{ id: "face", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 3, aimY: 4 }],
    };
    useProjectStore.setState({ paths: { p1: path }, autos: {}, hydrated: true });
    useEditorStore.getState().loadProject(path);
    useEditorStore.getState().setPlan({ samples: new Float64Array([0,1,1,0,0, 1,5,4,0,2]), stride: 5, count: 2, duration: 1 });
    const plannedStamp = currentEditorPlanStamp();
    useEditorStore.getState().setPlanStamp(plannedStamp);
    if (changed === "event") {
      useEditorStore.getState().updateWaypoint(1, { events: [{ id: "deploy-event", name: "Deploy", phase: "before" }] });
    } else if (changed === "command effect") {
      useBindingsStore.setState((state) => ({ bindings: { ...state.bindings, commands: state.bindings.commands.map((command) => ({
        ...command, effect: { kind: "set", target: { inline: { ...extension, frontM: 0.8 } } },
      })) } }));
    } else if (changed === "named extension") {
      useRobotStore.setState((state) => ({ config: { ...state.config,
        extensions: [{ id: "intake", name: "Intake", extension: { ...extension, frontM: 0.8 } }],
      } }));
    } else {
      useEditorStore.getState().updateRotTarget("face", { aimX: 10, aimY: 7 });
    }
    expect(currentEditorPlanStamp()).not.toBe(plannedStamp);
    useEditorStore.getState().saveProject();
    expect(useProjectStore.getState().paths.p1.thumb).toBeNull();
  },
);

test("thumbnail sampling handles single-point and empty limits", () => {
  const plan: PlanResult = { samples: new Float64Array([0,1,1,0,0, 1,5,4,0,2]), stride: 5, count: 2, duration: 1 };
  expect(downsamplePlan(plan, 1)).toEqual([0,1,1,0,0]);
  expect(downsamplePlan(plan, 0)).toEqual([]);
  expect(downsamplePlan(plan, Number.NaN)).toEqual([]);
});

test("setPlaying updates state", () => {
  useEditorStore.getState().setPlaying(true);
  expect(useEditorStore.getState().playing).toBe(true);
});

test("addWaypoint: first waypoint defaults to fixed 0, later ones to any; both get ids", () => {
  useEditorStore.getState().addWaypoint(1, 1);
  useEditorStore.getState().addWaypoint(2, 2);
  const wps = useEditorStore.getState().waypoints;
  expect(wps[0].heading).toEqual({ fixedRad: 0 });
  expect(wps[1].heading).toBe("any");
  expect(typeof wps[0].id).toBe("string");
  expect(wps[0].id).not.toBe(wps[1].id);
});

test("loadProject migrates a stored \"hold\" heading to \"any\" and keeps fixed and face point headings", () => {
  const stored = {
    id: "p1", name: "L", createdAt: 0, updatedAt: 0,
    waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0.5 } },
      { x: 2, y: 2, heading: "hold" as unknown as Heading },
      { x: 3, y: 2, heading: { fixedRad: 1 } },
      { x: 4, y: 2, heading: { facePoint: { x: 8, y: 4 } } },
      { x: 5, y: 2, heading: "hold" as unknown as Heading },
    ],
    fieldLen: 16, fieldWid: 8, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
  };
  useEditorStore.getState().loadProject(stored);
  expect(useEditorStore.getState().waypoints.map((w) => w.heading))
    .toEqual([{ fixedRad: 0.5 }, "any", { fixedRad: 1 }, { facePoint: { x: 8, y: 4 } }, "any"]);
});

test("loadProject migrates legacy 'tangent' heading to 'any', fixes index 0, assigns ids, seeds rotTargets", () => {
  const legacy = {
    id: "p1", name: "L", createdAt: 0, updatedAt: 0,
    // legacy data: heading "tangent" (cast through unknown; the field is typed to the new union)
    waypoints: [
      { x: 1, y: 1, heading: "tangent" as unknown as Heading },
      { x: 2, y: 2, heading: "tangent" as unknown as Heading },
    ],
    fieldLen: 16, fieldWid: 8, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
    rotTargets: [{ id: "r1", t: 0.5, deg: 90 }] as unknown as RotTarget[],
  };
  useEditorStore.getState().loadProject(legacy);
  const s = useEditorStore.getState();
  expect(s.waypoints[0].heading).toEqual({ fixedRad: 0 }); // index 0 -> fixed
  expect(s.waypoints[1].heading).toBe("any");              // later -> any
  expect(typeof s.waypoints[0].id).toBe("string");
  // legacy global-t target migrates to the per-segment model (single segment -> at = t)
  expect(s.rotTargets).toEqual(quantizeDocument([{ id: "r1", kind: "angle", segment: 1, at: 0.5, rad: Math.PI / 2 }]));
});

test("saveProject persists rotTargets back to the project store", () => {
  useProjectStore.setState({ paths: { p1: { ...sampleProject } }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.setState({ rotTargets: [{ id: "r9", kind: "angle", segment: 1, at: 0.25, rad: 45 * (Math.PI / 180) }], dirty: true });
  useEditorStore.getState().saveProject();
  expect(useProjectStore.getState().paths.p1.rotTargets).toEqual(quantizeDocument([{ id: "r9", kind: "angle", segment: 1, at: 0.25, rad: 45 * (Math.PI / 180) }]));
});

test("saveProject persists the path reset-odometry toggle", () => {
  useProjectStore.setState({ paths: { p1: { ...sampleProject } }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().setPathResetOdometry(false);
  useEditorStore.getState().saveProject();
  expect(useProjectStore.getState().paths.p1.resetOdometry).toBe(false);
});

test("updateWaypoint patches fields and marks dirty", () => {
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().updateWaypoint(1, { curve: "straight", follow: "purePursuit", maxVel: 2 });
  const w = useEditorStore.getState().waypoints[1];
  expect(w).toMatchObject({ curve: "straight", follow: "purePursuit", maxVel: 2 });
  expect(useEditorStore.getState().dirty).toBe(true);
});

test("changing one leg's curve leaves other legs unchanged and can be undone", () => {
  useEditorStore.getState().loadProject({ ...sampleProject, waypoints: [
    { x: 2, y: 2, heading: { fixedRad: 0 } },
    { x: 6, y: 2, heading: "any", curve: "smooth" },
    { x: 6, y: 6, heading: "any", curve: "smooth" },
    { x: 10, y: 6, heading: "any", curve: "smooth" },
  ] });
  useEditorStore.getState().updateWaypoint(2, { curve: "straight" });
  expect(useEditorStore.getState().waypoints.slice(1).map(w => w.curve)).toEqual(["smooth", "straight", "smooth"]);
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().waypoints.slice(1).map(w => w.curve)).toEqual(["smooth", "smooth", "smooth"]);
  useEditorStore.getState().redo();
  expect(useEditorStore.getState().waypoints.slice(1).map(w => w.curve)).toEqual(["smooth", "straight", "smooth"]);
});

test("insertWaypoint inserts after the index with a fresh id and hold heading", () => {
  useEditorStore.getState().loadProject(sampleProject); // 2 waypoints
  useEditorStore.getState().insertWaypoint(0, 3, 3);
  const wps = useEditorStore.getState().waypoints;
  expect(wps).toHaveLength(3);
  expect(wps[1]).toMatchObject({ x: 3, y: 3, heading: "any" });
  expect(typeof wps[1].id).toBe("string");
});

test("insertWaypoint at the last index appends after it", () => {
  useEditorStore.getState().loadProject(sampleProject); // 2 waypoints (indices 0,1)
  useEditorStore.getState().insertWaypoint(1, 7, 7);     // after the last
  const wps = useEditorStore.getState().waypoints;
  expect(wps).toHaveLength(3);
  expect(wps[2]).toMatchObject({ x: 7, y: 7 });
});

test("reorderWaypoint swaps neighbors and clamps at the ends", () => {
  useEditorStore.getState().loadProject(sampleProject);
  const id0 = useEditorStore.getState().waypoints[0].id;
  useEditorStore.getState().reorderWaypoint(0, 1); // move first down
  expect(useEditorStore.getState().waypoints[1].id).toBe(id0);
  useEditorStore.getState().reorderWaypoint(0, -1); // already first -> no-op
  expect(useEditorStore.getState().waypoints[1].id).toBe(id0);
});

test("undo and redo keep a selected command attached to its reordered waypoint", () => {
  useEditorStore.setState({ waypoints: [
    { x: 1, y: 1, heading: "any" },
    { x: 2, y: 2, heading: "any", events: [{ id: "hook", name: "Deploy", phase: "before" }] },
    { x: 3, y: 3, heading: "any" },
  ], selectedHook: { index: 1, eventId: "hook" }, hover: { kind: "marker", index: 1, eventId: "hook" } });
  useEditorStore.getState().reorderWaypoint(1, 1);
  expect(useEditorStore.getState().selectedHook).toEqual({ index: 2, eventId: "hook" });
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().selectedHook).toEqual({ index: 1, eventId: "hook" });
  expect(useEditorStore.getState().hover).toBeNull();
  useEditorStore.getState().redo();
  expect(useEditorStore.getState().selectedHook).toEqual({ index: 2, eventId: "hook" });
  expect(useEditorStore.getState().hover).toBeNull();
});

test("rotation-target CRUD", () => {
  useEditorStore.getState().addRotTarget(1, 0.5, Math.PI / 2);
  const rt = useEditorStore.getState().rotTargets[0];
  expect(rt).toMatchObject(quantizeDocument({ segment: 1, at: 0.5, rad: Math.PI / 2 }));
  expect(useEditorStore.getState().selectedRot).toBe(rt.id);
  useEditorStore.getState().updateRotTarget(rt.id, { rad: 120 * (Math.PI / 180) });
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ kind: "angle", rad: 2.0944 });
  useEditorStore.getState().deleteRotTarget(rt.id);
  expect(useEditorStore.getState().rotTargets).toHaveLength(0);
  expect(useEditorStore.getState().selectedRot).toBeNull();
});

test("addEvent appends a default 'after' event with an id and marks dirty", () => {
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().addEvent(1);
  const ev = useEditorStore.getState().waypoints[1].events!;
  expect(ev).toHaveLength(1);
  expect(ev[0]).toMatchObject({ phase: "after", name: "" });
  expect(typeof ev[0].id).toBe("string");
  expect(useEditorStore.getState().dirty).toBe(true);
});

test("updateEvent patches by id; deleteEvent removes by id", () => {
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().addEvent(1);
  const id = useEditorStore.getState().waypoints[1].events![0].id;
  useEditorStore.getState().updateEvent(1, id, { name: "scoreHigh", phase: "at", fraction: 0.3 });
  expect(useEditorStore.getState().waypoints[1].events![0]).toMatchObject({ name: "scoreHigh", phase: "at", fraction: 0.3 });
  useEditorStore.getState().deleteEvent(1, id);
  expect(useEditorStore.getState().waypoints[1].events).toHaveLength(0);
});

test("recovery fields set via updateWaypoint and persist round-trip", () => {
  useProjectStore.setState({ paths: { p1: { ...sampleProject } }, autos: {}, hydrated: true });
  useEditorStore.getState().loadProject(sampleProject);
  useEditorStore.getState().addEvent(1);
  useEditorStore.getState().updateWaypoint(1, { failCase: { timeoutSec: 2, command: "back" }, until: "hopper.full", timeout: 5, tolerance: { transM: 0.1, rotRad: 5 * (Math.PI / 180) } });
  useEditorStore.getState().saveProject();
  const saved = useProjectStore.getState().paths.p1.waypoints[1];
  expect(saved.events).toHaveLength(1);
  expect(saved.failCase).toEqual({ timeoutSec: 2, command: "back" });
  expect(saved.until).toBe("hopper.full");
  expect(saved.timeout).toBe(5);
  expect(saved.tolerance).toEqual(quantizeDocument({ transM: 0.1, rotRad: 5 * (Math.PI / 180) }));
});

test("loadProject migrates a stored extensionMode 'inherit' to 'auto'", () => {
  const proj = {
    id: "p1", name: "p", createdAt: 0, updatedAt: 0,
    fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
    waypoints: [
      { x: 0, y: 0, heading: { fixedRad: 0 } },
      { x: 1, y: 0, heading: "any", extensionMode: "inherit" as unknown as "auto" },
    ],
  } as unknown as PathProject;
  useEditorStore.getState().loadProject(proj);
  expect(useEditorStore.getState().waypoints[1].extensionMode).toBe("auto");
});
