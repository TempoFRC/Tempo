import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useEditorStore, uid } from "../features/paths/pathEditorStore";
import { navigate } from "./router";
import type { PlannerService } from "../planner/types";
import { PLAN_ROTATION_DEFAULTS } from "../planner/types";
import { useProjectStore, type FolderSection } from "../workspace/projectStore";
import { usePackStore, selectActivePack } from "../features/packs/packStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { countNodes } from "../features/autos/tree";
import { generateAutoCode, generatePathCode } from "../code/codegen";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { buildCommandCallMap, buildEffectMap } from "../features/bindings/extensionResolve";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import { useRobotStore } from "../features/robot/robotStore";
import { robotConfigCode, footprintConfigCode } from "../features/robot/code/robotCodegen";

const SAMPLE = { xs: [2, 8, 6], ys: [2, 6.5, 1] };

export function installDriverHooks(planner: PlannerService): void {
  (window as any).__tempoEditor = {
    ready: true,
    enterPath() { navigate({ view: "path", id: "depot-run" }); },
    showHome() { navigate({ view: "home" }); },
    get atHome() { return useEditorStore.getState().screen.view === "home"; },
    get sampleCount() { return useEditorStore.getState().plan?.count ?? 0; },
    async planSample() {
      const r = await planner.planPreview({ ...SAMPLE, maxV: 4.5, maxA: 3, maxC: 8.1, samples: 240, modes: [], tx: [], ty: [], ...PLAN_ROTATION_DEFAULTS });
      useEditorStore.getState().setPlan(r);
      return { samples: r.count, duration: r.duration };
    },
    setScrub(frac: number) {
      const st = useEditorStore.getState();
      if (st.plan) st.setCursorT(Math.max(0, Math.min(1, frac)) * st.plan.duration);
    },
    state() {
      const st = useEditorStore.getState();
      return { view: st.screen.view, samples: st.plan?.count ?? 0, cursorT: st.cursorT, duration: st.plan?.duration ?? 0 };
    },
    get projectCount() { return Object.keys(useProjectStore.getState().paths).length; },
    get homeReady() { return useProjectStore.getState().hydrated; },
    createPath(name: string) { return useProjectStore.getState().newPath(name).id; },
    openPath(id: string) { navigate({ view: "path", id }); },
    selectTool(_t: "add" | "select") { /* no-op: the canvas is direct-manipulation */ },
    addWaypointAt(x: number, y: number) { useEditorStore.getState().addWaypoint(x, y); },
    get waypointCount() { return useEditorStore.getState().waypoints.length; },
    insertWaypoint(after: number, x: number, y: number) { useEditorStore.getState().insertWaypoint(after, x, y); },
    addRotTarget(segment: number, at: number, deg: number) { useEditorStore.getState().addRotTarget(segment, at, deg * (Math.PI / 180)); },
    get rotTargetCount() { return useEditorStore.getState().rotTargets.length; },
    addConstraintZone(startT: number, endT: number, maxVel: number) {
      const st = useEditorStore.getState();
      st.addZone();
      const z = useEditorStore.getState().constraintZones.slice(-1)[0];
      st.updateZone(z.id, { startT, endT, maxVel });
    },
    get constraintZoneCount() { return useEditorStore.getState().constraintZones.length; },
    savePose(i: number, name: string) {
      const st = useEditorStore.getState();
      const w = st.waypoints[i]; if (!w) return null;
      const heading = typeof w.heading === "object" && w.heading !== null && "fixedRad" in w.heading ? w.heading.fixedRad : 0;
      const pose = usePoseStore.getState().newPose(name, { x: w.x, y: w.y, headingRad: heading });
      st.updateWaypoint(i, { poseId: pose.id });
      return pose.id;
    },
    get poseCount() { return Object.keys(usePoseStore.getState().poses).length; },
    openPoses() { navigate({ view: "poses" }); },
    createFolder(section: FolderSection, name: string) { useProjectStore.getState().createFolder(section, name); },
    moveToFolder(section: FolderSection, id: string, folder: string | null) { useProjectStore.getState().moveToFolder(section, id, folder); },
    addEvent(i: number, name: string, phase: "before" | "during" | "after" | "at") {
      const st = useEditorStore.getState();
      st.addEvent(i);
      const events = useEditorStore.getState().waypoints[i].events!;
      st.updateEvent(i, events[events.length - 1].id, { name, phase });
    },
    setFailCase(i: number, timeoutSec: number | null, command: string) { useEditorStore.getState().updateWaypoint(i, { failCase: { timeoutSec, command } }); },
    setUntil(i: number, trigger: string) { useEditorStore.getState().updateWaypoint(i, { until: trigger }); },
    eventCount(i: number) { return useEditorStore.getState().waypoints[i]?.events?.length ?? 0; },
    openPackSection() { navigate({ view: "packs" }); },
    openPack(id: string) { navigate({ view: "packs", id }); },
    firstPackId() { return Object.keys(usePackStore.getState().packs)[0] ?? null; },
    packShapeCount() { return usePackEditorStore.getState().derived?.shapes.length ?? 0; },
    packAddRect(minX: number, minY: number, maxX: number, maxY: number) {
      const st = usePackEditorStore.getState();
      const block = `\n[[obstacles]]\nid = "${uid("shape")}"\nshape = "rectangle"\nminM = [${minX}, ${minY}]\nmaxM = [${maxX}, ${maxY}]\nalliance = "blue"\n`;
      st.setToml(`${st.toml.replace(/\s*$/, "")}\n${block}`);
    },
    packExportToml() { return usePackEditorStore.getState().toml; },
    packDerivedRedCount() { const d = usePackEditorStore.getState().derived; return d ? d.shapes.filter((s) => s.alliance === "Red").length : 0; },
    openAuto(id: string) { navigate({ view: "auto", id }); },
    firstAutoId() { return Object.keys(useProjectStore.getState().autos)[0] ?? null; },
    autoAddPath(pathId: string) {
      const a = useAutoEditorStore.getState().auto; if (!a) return;
      useAutoEditorStore.getState().addComposer(a.root.id, pathId);
    },
    autoAddWait(seconds: number) {
      const a = useAutoEditorStore.getState().auto; if (!a) return;
      useAutoEditorStore.getState().addWait(a.root.id, seconds);
    },
    autoNodeCount() { const a = useAutoEditorStore.getState().auto; return a ? countNodes(a.root) : 0; },
    autoTimelineTotal() { return useAutoEditorStore.getState().timeline.totalS; },
    autoGenCode(lang: "java" | "python" | "cpp") {
      const a = useAutoEditorStore.getState().auto;
      if (!a) return { ok: false as const, issues: [{
        code: "missing_auto", severity: "blocking" as const, ownerId: "driver",
        path: "document", message: "No auto is open for code generation.",
      }] };
      const autos = useProjectStore.getState().autos, paths = useProjectStore.getState().paths;
      return generateAutoCode(a, lang, {
        allianceGeometry: selectActivePack(usePackStore.getState()) ?? undefined,
        composer: (id) => paths[id],
        setlist: (id) => autos[id],
        namedCommands: buildNamedCommandLookup(useBindingsStore.getState().bindings.commands),
        sensors: buildSensorLookup(useBindingsStore.getState().bindings.sensors),
      }, useSettingsStore.getState().wpilibYear);
    },
    pathGenCode(lang: "java" | "python" | "cpp") {
      const s = useEditorStore.getState();
      const stored = s.pathId ? useProjectStore.getState().paths[s.pathId] : undefined;
      const name = s.pathName || "Path";
      const rc = useRobotStore.getState().config;
      const effects = buildEffectMap(useBindingsStore.getState().bindings.commands, rc.extensions ?? []);
      return generatePathCode({ id: s.pathId ?? "path", name, codeName: s.codeName, createdAt: 0, updatedAt: 0,
        waypoints: s.waypoints, maxV: s.maxV, maxA: s.maxA, maxC: s.maxC, fieldLen: s.fieldLen, fieldWid: s.fieldWid,
        maxOmega: s.maxOmega, maxAlpha: s.maxAlpha,
        rotTargets: s.rotTargets, constraintZones: s.constraintZones, endVel: s.endVel, origin: stored?.origin, resetOdometry: s.resetOdometry } as any, lang, effects,
        buildCommandCallMap(useBindingsStore.getState().bindings.commands, useBindingsStore.getState().bindings.sensors),
        buildSensorLookup(useBindingsStore.getState().bindings.sensors));
    },
    openRobot() { navigate({ view: "robot" }); },
    setRobotField(patch: Record<string, unknown>) {
      useRobotStore.getState().setRobot((c) => ({ ...c, ...patch }));
    },
    robotSetModule(id: string, patch: Record<string, unknown>) {
      useRobotStore.getState().setRobot((c) => ({
        ...c,
        modules: c.modules.map((m) => (m.id === id ? { ...m, ...patch } : m)),
      }));
    },
    robotCode(lang: "java" | "python" | "cpp") {
      return robotConfigCode(useRobotStore.getState().config, lang);
    },
    footprintCode(lang: "java" | "python" | "cpp") {
      return footprintConfigCode(useRobotStore.getState().config, lang);
    },
    /** compatibility hook for the complete footprint configuration. */
    bumperCode(lang: "java" | "python" | "cpp") {
      return footprintConfigCode(useRobotStore.getState().config, lang);
    },
  };
}
