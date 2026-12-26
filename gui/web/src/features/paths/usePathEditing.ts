import { practiceRealm, workspaceGeneration } from "../../workspace/activity";
import { observePractice, practiceGeneration, practiceSignal } from "../../tutorial/signals";
// the editing session of one path: loading it into the path editor store,
// marking it open for code sync, the routed preview sent on the next task
// after each edit, and the autosave into the workspace. The Paths page runs one, and a
// view that edits a path in place runs the same one.
import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState, useSyncExternalStore } from "react";
import { canSaveWorkspaceEdits, useBindingsStore } from "../bindings/bindingsStore";
import { flushCodeBuffers } from "../../code/useCodeBuffer";
import { usePackStore, selectActivePack } from "../packs/packStore";
import { projectWpilibRelease, subscribeProjectWpilib } from "../robot/deriveConstraints";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { drivetrainPlanStamp } from "../robot/mecanum";
import { useProjectStore } from "../../workspace/projectStore";
import { usePlanner } from "../../planner/plannerContext";
import { isPlanStale } from "../../planner/planStamp";
import { createPreviewScheduler } from "../../planner/previewScheduler";
import { invalidateActivePackLoad, planPreviewRouted, previewFootprint } from "../../planner/routedPreviewCache";
import { editorRoutedInputs } from "./editorPlanInputs";
import { configuredRobotLimits, robotAngularLimits } from "./pathLimits";
import { currentEditorPlanStamp, downsamplePlan, useEditorStore } from "./pathEditorStore";

/** how long edits settle before they are written to the workspace, ms. */
export const AUTOSAVE_MS = 600;
/**
 * the run a preview is guaranteed before a newer edit aborts it. A routed
 * preview of a dragged waypoint takes about 1 ms in Chromium and WebKit, so a
 * drag shows plans at the planner's rate at any pointer rate; a preview still
 * running at this age is abandoned for the newer edit.
 */
export const PREVIEW_SUPERSEDE_AFTER_MS = 100;

export interface PathEditing {
  /** a preview is in flight, or the drawn plan is behind the path's inputs. */
  planning: boolean;
  /** a preview is in flight that the drawn plan's stamp does not already show as behind. */
  busy: boolean;
  /** the drawn line is not the routed (obstacle-aware) plan. */
  unrouted: boolean;
  unroutedReason: string | undefined;
  /** why the path could not be planned at all. */
  blockedReason: string | undefined;
  /** the drawn plan was made from other inputs than the path's current ones. */
  stale: boolean;
  /** unsaved edits wait for the autosave. */
  dirty: boolean;
  /** drop the cached pack load and plan again. */
  retry: () => void;
  /** write pending edits to the workspace now. */
  save: () => void;
}

/**
 * edit the saved path `id` in the path editor store while mounted: load it,
 * hold it open (isPathOpen), plan it on the next task after each edit, and
 * write edits back 600 ms after they settle, or at once on pagehide. A workspace import
 * loads it again from the new workspace; a path the workspace does not have
 * is never loaded or held open. Unmounting cancels the pending autosave; a
 * host that closes with edits pending calls `save`.
 */
export function usePathEditing(id: string | null): PathEditing {
  const planner = usePlanner();
  const pathId = useEditorStore((s) => s.pathId);
  const origin = useProjectStore((s) => (pathId ? s.paths[pathId]?.origin : undefined));
  const dirty = useEditorStore((s) => s.dirty);
  const waypoints = useEditorStore((s) => s.waypoints);
  const rotTargets = useEditorStore((s) => s.rotTargets);
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const endVel = useEditorStore((s) => s.endVel);
  const avoidZones = useEditorStore((s) => s.avoidZones);
  const disableZones = useEditorStore((s) => s.disableZones);
  const enableZones = useEditorStore((s) => s.enableZones);
  const maxV = useEditorStore((s) => s.maxV);
  const maxA = useEditorStore((s) => s.maxA);
  const maxC = useEditorStore((s) => s.maxC);
  const maxOmega = useEditorStore((s) => s.maxOmega);
  const maxAlpha = useEditorStore((s) => s.maxAlpha);
  const planEpoch = useEditorStore((s) => s.planEpoch);
  const planStamp = useEditorStore((s) => s.planStamp);
  const drivetrainType = useRobotStore((s) => s.config.drivetrainType);
  // track width for a differential drive, strafe efficiency and wheel lever arm for mecanum.
  const drivetrainStamp = useRobotStore((s) => drivetrainPlanStamp(s.config));
  // what the plan takes from the robot beside its drivetrain and body: the limits it runs
  // with and the preferred obstacle gap. The limits follow the default path limits and the
  // connected project's WPILib release too.
  const defaultLimits = useSettingsStore((s) => JSON.stringify([s.maxV, s.maxA, s.maxC, s.autoPathLimits]));
  const wpilibRelease = useSyncExternalStore(subscribeProjectWpilib, projectWpilibRelease);
  const robotLimitsStamp = useRobotStore((s) => JSON.stringify([configuredRobotLimits(s.config), robotAngularLimits(s.config),
    s.config.obstacleMarginM ?? 0.10, defaultLimits, wpilibRelease]));
  const cmds = useBindingsStore((s) => s.bindings.commands);
  const exts = useRobotStore((s) => s.config.extensions ?? []);
  // pack + robot-footprint stamps: a change to either re-plans (and re-loads the pack).
  const packStamp = usePackStore((s) => { const p = selectActivePack(s); return p ? `${p.id}:${p.updatedAt}` : "none"; });
  const bodyDimensions = useRobotStore((s) => {
    const c = s.config;
    return `${c.drivetrain.length}|${c.drivetrain.width}|${c.bumper.front}|${c.bumper.back}|${c.bumper.left}|${c.bumper.right}`;
  });
  const footprintStamp = useMemo(() => JSON.stringify(previewFootprint(waypoints)), [waypoints, cmds, exts, bodyDimensions]);
  // the alliance the path is drawn for changes what the pack looks like to the
  // router, so it is part of the frame the plan was made against.
  const frameStamp = `${packStamp}|${origin ?? "blue"}`;
  const planSeq = useRef(0);
  const [unrouted, setUnrouted] = useState(false);
  const [planning, setPlanning] = useState(false);
  const [unroutedReason, setUnroutedReason] = useState<string | undefined>(undefined);
  const [blockedReason, setBlockedReason] = useState<string | undefined>(undefined);
  // the shown reason, read by a request as it starts.
  const blocked = useRef<string | undefined>(undefined);
  const setBlocked = useCallback((reason: string | undefined) => { blocked.current = reason; setBlockedReason(reason); }, []);
  // a newer edit makes a running preview older than PREVIEW_SUPERSEDE_AFTER_MS
  // obsolete: it stops at the planner's next step and the newer request plans.
  const [previewScheduler] = useState(() => createPreviewScheduler((error) => console.error("Preview task failed", error),
    { supersede: true, supersedeAfterMs: PREVIEW_SUPERSEDE_AFTER_MS }));

  // load the path once per id and per workspace, and hold it open while mounted.
  // Its waypoint ids are the saved ones (ensureWaypointIds), so a leg a drive
  // command stores by waypoint id names the same waypoint in the editor.
  const generation = useProjectStore((s) => s.generation);
  useEffect(() => {
    if (!id) return;
    const editor = useEditorStore.getState();
    const p = useProjectStore.getState().ensureWaypointIds(id);
    if (!p) return;
    if (!practiceRealm() || editor.pathId !== id) editor.loadProject(p);
    editor.setOpenPath(id);
    return () => {
      if (useEditorStore.getState().openPathId === id) useEditorStore.getState().setOpenPath(null);
    };
  }, [id, generation]);

  const externalVersion = useProjectStore((s) => id ? s.externalPathVersions[id] ?? 0 : 0);
  useEffect(() => {
    const editor = useEditorStore.getState();
    if (!id || editor.pathId !== id || editor.externalPathVersion === externalVersion) return;
    const updated = useProjectStore.getState().paths[id];
    if (!updated) return;
    if (editor.dirty) useEditorStore.setState({ saveConflict: true });
    else editor.loadProject(updated);
  }, [id, externalVersion]);

  // completed previews retain their input stamp while newer coordinates wait.
  // context changes invalidate results from another document, field or robot.
  const topologyStamp = JSON.stringify(waypoints.map((waypoint) => waypoint.id));
  useLayoutEffect(() => () => {
    planSeq.current += 1;
    previewScheduler.cancel();
  }, [previewScheduler, planner, id, pathId, frameStamp, footprintStamp, drivetrainType, drivetrainStamp, robotLimitsStamp, topologyStamp, planEpoch]);

  const replan = useCallback((pass?: AbortSignal) => {
    const st = useEditorStore.getState();
    const myId = ++planSeq.current;
    if (st.waypoints.length < 2) {
      st.setPlan(null); st.setPlanStamp(null);
      setBlocked(undefined); setUnrouted(false); setUnroutedReason(undefined); setPlanning(false);
      return;
    }
    // the stamp is taken from the inputs this request plans from, so a result
    // landing later is attributed to the numbers that produced it.
    const stamp = currentEditorPlanStamp();
    // a drawn plan already behind its inputs reads as planning without the
    // flag, so an edit per frame does not render the page twice more per frame.
    if (blocked.current !== undefined || !isPlanStale(st.planStamp, stamp)) setPlanning(true);
    const generation = practiceGeneration();
    const activity = workspaceGeneration();
    const workspace = useProjectStore.getState().generation;
    // the plan, its stamp and the page's state change in one task, so they render once.
    const settle = () => setPlanning(stamp !== currentEditorPlanStamp());
    return planPreviewRouted(planner, editorRoutedInputs(st), undefined, pass).then(({ plan, routed, reason }) => {
      if (myId !== planSeq.current) return;
      useEditorStore.setState({ plan, planStamp: stamp });
      const current = useEditorStore.getState();
      const projects = useProjectStore.getState();
      const path = current.pathId && current.pathId === st.pathId && current.openPathId === current.pathId
        ? projects.paths[current.pathId] : undefined;
      // Autosave can clear an old thumbnail before its matching preview finishes.
      if (path?.thumb === null && plan && !current.dirty && !current.saveConflict && canSaveWorkspaceEdits()
        && workspaceGeneration() === activity && projects.generation === workspace
        && current.externalPathVersion === (projects.externalPathVersions[path.id] ?? 0)
        && stamp === currentEditorPlanStamp()) {
        projects.fillPathThumbnail(path, { samples: downsamplePlan(plan) });
      }
      practiceSignal({ kind: "plan", generation, stamp, plan, routed, error: reason });
      setUnrouted(!routed);
      setUnroutedReason(reason);
      setBlocked(undefined);
      settle();
    }).catch((error) => {
      // a superseded preview is replaced by the request that aborted it, which settles the flag.
      if (pass?.aborted || myId !== planSeq.current) return;
      if (stamp !== currentEditorPlanStamp()) { settle(); return; }
      const s = useEditorStore.getState();
      s.setPlan(null);
      s.setPlanStamp(null);
      s.setPlaying(false);
      setBlocked(error instanceof Error ? error.message : String(error));
      practiceSignal({ kind: "plan", generation, stamp, plan: null, routed: false, error: String(error) });
      setUnrouted(false);
      settle();
    });
  }, [planner, packStamp, footprintStamp]);

  useEffect(() => {
    if (useEditorStore.getState().waypoints.length < 2) {
      previewScheduler.cancel();
      void replan();
    } else {
      previewScheduler.schedule(replan);
    }
  }, [waypoints, rotTargets, constraintZones, maxV, maxA, maxC, maxOmega, maxAlpha, endVel, avoidZones, disableZones, enableZones, drivetrainType, drivetrainStamp, robotLimitsStamp, frameStamp, footprintStamp, replan, previewScheduler, id, pathId, planEpoch]);

  // Compare current inputs with the drawn plan's stamp on every render to
  // detect stale previews, including after undo and reload.
  const stale = isPlanStale(planStamp, currentEditorPlanStamp());

  // debounced autosave.
  useEffect(() => {
    if (!dirty) return;
    const handle = setTimeout(() => useEditorStore.getState().saveProject(), AUTOSAVE_MS);
    return () => clearTimeout(handle);
  }, [dirty, waypoints, avoidZones, disableZones, enableZones]);

  // a page closed or reloaded inside the autosave delay writes the pending edits first,
  // a Code view's buffered text among them.
  useEffect(() => {
    const flush = () => {
      flushCodeBuffers();
      const editor = useEditorStore.getState();
      if (editor.dirty && canSaveWorkspaceEdits()) editor.saveProject();
    };
    window.addEventListener("pagehide", flush);
    return () => window.removeEventListener("pagehide", flush);
  }, []);

  const retry = useCallback(() => {
    planSeq.current += 1;
    invalidateActivePackLoad(planner);
    previewScheduler.schedule(replan);
  }, [planner, previewScheduler, replan]);
  useEffect(() => observePractice((signal) => { if (signal.kind === "retry") retry(); }), [retry]);
  const save = useCallback(() => useEditorStore.getState().saveProject(), []);

  return { planning: planning || (stale && !blockedReason), busy: planning, unrouted, unroutedReason, blockedReason, stale, dirty, retry, save };
}
