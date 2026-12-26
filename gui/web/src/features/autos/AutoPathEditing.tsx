// An embedded path session saves on exit and shares the auto's camera. The
// edited drive keeps its step's color on the field, and the rest of the auto
// shows dimmed under it.
import { useEffect, useMemo, useRef } from "react";
import { useLeaveGuard } from "../../app/leaveGuard";
import { PathSaveConflict } from "../paths/PathSaveConflict";
import { DOCUMENT_ATTRIBUTE, useEditorDocument } from "../../app/editorDocuments";
import { CanvasStage } from "../../canvas/CanvasStage";
import { AutoCanvas, useAutoUnderlay } from "../../canvas/AutoCanvas";
import { pathDisplacement, usePathAllianceView } from "../../canvas/view/allianceView";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePathExit } from "../paths/usePathExit";
import { usePathEditing } from "../paths/usePathEditing";
import { pathDocument } from "../paths/pathDocument";
import type { AuthoringAlliance } from "../../planner/allianceFrame";
import type { FieldViewSession } from "../../canvas/view/useFieldView";
import { pushLivePlan } from "./livePlan";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { startingStepId } from "./stepStyle";
import { useStepStyles } from "./stepDescribe";
import { findNode, type RunCommand, type RunStep, type SetlistNode } from "./tree";
import type { AutoWaypoints } from "../paths/AutoWaypointContext";
import { commandWaypoint } from "./runCommands";
import { isRunEnding } from "./DriveEnding";

/** how strongly the rest of the auto shows under the path being edited. */
const UNDERLAY_OPACITY = 0.35;
const REGION = { [DOCUMENT_ATTRIBUTE]: "path" } as const;
const NO_COMMANDS: readonly RunCommand[] = [];

/**
 * the field for the edited path, which also holds its editing session: the
 * path loads when it mounts and saves when it goes.
 */
export function AutoPathField({ pathId, stepId, alliance, viewSession, onDone }: {
  pathId: string; stepId: string; alliance: AuthoringAlliance; viewSession?: FieldViewSession; onDone?: () => void;
}) {
  const editing = usePathEditing(pathId);
  const { save } = editing;
  const view = usePathAllianceView(alliance);
  const viewRef = useRef(view);
  viewRef.current = view;
  const keys = useMemo(() => pathDocument((dx, dy) => pathDisplacement(dx, dy, viewRef.current)), []);
  const playing = useAutoEditorStore((s) => s.playing);
  const cursorS = useAutoEditorStore((s) => s.cursorS);
  const autoId = useAutoEditorStore((s) => s.auto?.id);
  usePathExit(onDone, viewSession);
  useLeaveGuard(() => {
    const editor = useEditorStore.getState();
    return editor.pathId !== pathId || !editor.dirty || editor.saveProject();
  });
  useEditorDocument("path", keys);
  const plan = useEditorStore((s) => (s.pathId === pathId ? s.plan : null));
  const waypoints = useEditorStore((s) => (s.pathId === pathId ? s.waypoints : null));
  useEffect(() => { pushLivePlan(pathId, plan, plan && useEditorStore.getState().currentProject()); }, [pathId, plan, waypoints]);
  // leaving the path writes what waits for the autosave, and the auto's own
  // plan shows again. A workspace import loads the path again (usePathEditing),
  // and the copy from the old workspace is never written over the new one.
  const generation = useProjectStore((s) => s.generation);
  useEffect(() => () => {
    const editor = useEditorStore.getState();
    if (useProjectStore.getState().generation === generation && editor.pathId === pathId && editor.dirty) save();
    pushLivePlan(pathId, null);
  }, [pathId, save, generation]);
  const hidden = useMemo(() => new Set([stepId]), [stepId]);
  const underlay = useAutoUnderlay(hidden, UNDERLAY_OPACITY);
  // the step's own waypoint commands mark its run of the path, and the step that starts the auto flies the start flag.
  const commands = useAutoEditorStore((s) => {
    const node = s.auto ? findNode(s.auto.root as SetlistNode, stepId) : null;
    return node?.kind === "composer" ? node.commands ?? NO_COMMANDS : NO_COMMANDS;
  });
  const open = useAutoEditorStore((s) => s.selectedRunCommandId);
  const starts = useAutoEditorStore((s) => s.auto != null && startingStepId(s.auto.root as SetlistNode, {
    pathById: (id) => useProjectStore.getState().paths[id], setlistRoot: (id) => useProjectStore.getState().autos[id]?.root,
  }) === stepId);
  const color = useStepStyles()?.byId.get(stepId)?.color;
  const runCommands = useMemo(() => ({ commands, open, color, onOpen: (id: string) => useAutoEditorStore.getState().selectRunCommand(id, true) }),
    [commands, open, color]);
  if (playing || cursorS > 0) return <AutoCanvas viewSession={viewSession} />;
  return <div {...REGION} data-testid="auto-path-field" style={{ position: "absolute", inset: 0 }}>
    <div className="editor__status"><PathSaveConflict /></div>
    <CanvasStage viewSession={viewSession} viewDocumentKey={autoId} viewField={view.geometry} viewAlliance={alliance} underlay={underlay} startFlag={starts} runCommands={runCommands} routeColor={color} />
  </div>;
}

/**
 * what the waypoint list and inspector read while the auto edits `step`'s
 * path in place: the path's name, and how many of the step's own commands run
 * at each waypoint.
 */
export function useAutoWaypoints(step: Extract<RunStep, { kind: "composer" }> | null): AutoWaypoints | null {
  const path = useProjectStore((s) => step ? s.paths[step.composerId] : undefined);
  return useMemo(() => {
    if (!step || !path) return null;
    const counts = new Map<number, number>();
    for (const entry of step.commands ?? []) {
      if (isRunEnding(entry)) continue;
      const at = commandWaypoint(entry, path);
      if (at != null) counts.set(at, (counts.get(at) ?? 0) + 1);
    }
    return { commandsAt: (index) => counts.get(index) ?? 0 };
  }, [step, path]);
}
