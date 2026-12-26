import { flushSync } from "react-dom";
import { flushCodeBuffers } from "../../code/useCodeBuffer";
import { usePathExit } from "./usePathExit";
import type { FieldViewSession } from "../../canvas/view/useFieldView";
import { useBindingsStore } from "../bindings/bindingsStore";
// the field column holds the field, its tool bar and the timeline; the panel
// edits the path, the selected waypoint or the selected item, and its Code tab
// holds the path's code. Field, timeline and panel selections address the same leg.
import { type ComponentProps, useCallback, useEffect, useMemo, useRef, useState } from "react";
import { EditorShell, useEditorMode } from "../../app/EditorShell";
import { CanvasStage } from "../../canvas/CanvasStage";
import { PathCodeMode } from "./PathCodeMode";
import { PlaybackBar } from "./PlaybackBar";
import { PathPanel } from "./PathPanel";
import { PathToolbar } from "./PathToolbar";
import { differentialDepartureIssues, pathIssues, type PathIssue } from "./pathIssues";
import { navigate } from "../../app/router";
import { useEditorDocument } from "../../app/editorDocuments";
import { CodeBlockedNote } from "../../components/code/CodeBlockedNote";
import { useEditorStore, selectDragging, currentEditorPlanStamp, selectPathItem } from "./pathEditorStore";
import { isPlanStale } from "../../planner/planStamp";
import { projectSaveLabel, useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { usePackStore, selectActivePack } from "../packs/packStore";
import { PlanStatus } from "../../planner/PlanStatus";
import { buildCommandCallMap, buildEffectMap } from "../bindings/extensionResolve";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { useSettingsStore } from "../settings/settingsStore";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { MAX_SETLIST_STRING_LENGTH } from "../autos/tree";
import { EditorHeader } from "../../components/layout/EditorHeader";
import { Modal } from "../../components/layout/Modal";
import { usePathEditing } from "./usePathEditing";
import { PathSaveConflict } from "./PathSaveConflict";
import { useLeaveGuard } from "../../app/leaveGuard";
import { PATH_DOCUMENT } from "./pathDocument";
import { useSteadyWaypoints } from "./useSteadyWaypoints";
import { usePathProblems } from "./pathProblems";

export function PathScreen() {
  const [viewSession] = useState<FieldViewSession>(() => ({}));
  const [mode, setMode, codeRequest] = useEditorMode("path");
  const screen = useEditorStore((s) => s.screen);
  const pathId = useEditorStore((s) => s.pathId);
  const storedPath = useProjectStore((s) => (pathId ? s.paths[pathId] : undefined));
  const name = useEditorStore((s) => s.pathName);
  const codeInvalid = useEditorStore((s) => s.codeInvalid);
  const codeBlocked = useEditorStore((s) => s.codeBlocked);
  const origin = storedPath?.origin;
  const dirty = useEditorStore((s) => s.dirty);
  const saveConflict = useEditorStore((s) => s.saveConflict);
  const saving = useProjectStore((s) => s.saving.paths);
  const waypoints = useSteadyWaypoints();
  const rotTargets = useEditorStore((s) => s.rotTargets);
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const endVel = useEditorStore((s) => s.endVel);
  const avoidZones = useEditorStore((s) => s.avoidZones);
  const disableZones = useEditorStore((s) => s.disableZones);
  const enableZones = useEditorStore((s) => s.enableZones);
  const resetOdometry = useEditorStore((s) => s.resetOdometry);
  const fieldLen = useEditorStore((s) => s.fieldLen);
  const fieldWid = useEditorStore((s) => s.fieldWid);
  const maxV = useEditorStore((s) => s.maxV);
  const maxA = useEditorStore((s) => s.maxA);
  const maxC = useEditorStore((s) => s.maxC);
  const cmds = useBindingsStore((s) => s.bindings.commands);
  const sensorBindings = useBindingsStore((s) => s.bindings.sensors);
  const defaultLang = useSettingsStore((s) => s.defaultLang);
  const exts = useRobotStore((s) => s.config.extensions ?? []);
  const hasPack = usePackStore((s) => selectActivePack(s) != null);
  // picking an item from the field shows it in Properties.
  const itemKey = useEditorStore((s) => {
    const item = selectPathItem(s);
    return item ? JSON.stringify(item) : null;
  });
  useEffect(() => {
    if (itemKey != null && !useEditorStore.getState().codeBlocked) setMode("list");
  }, [itemKey, setMode]);
  const [mirrorError, setMirrorError] = useState<string | null>(null);

  // loading, planning and autosave: the path's editing session. A path the
  // workspace does not have, such as one a workspace import removed, closes.
  const routeId = screen.view === "path" ? screen.id : null;
  const editing = usePathEditing(routeId);
  const missing = useProjectStore((s) => routeId != null && s.paths[routeId] == null);
  useEffect(() => { if (missing) navigate({ view: "home" }, { leave: false }); }, [missing]);

  // undo, redo and the keys that edit the path reach it through the page's one key listener.
  useEditorDocument("path", PATH_DOCUMENT);

  // what stands between this path and usable code, plus the advice the emitter
  // cannot give (a start heading autos can rely on). Finding them runs the
  // emitter once per language, so a drag holds its last answer and asks again
  // when the pointer is released: a 20-frame drag costs 3 runs, not 60.
  const effects = useMemo(() => buildEffectMap(cmds, exts), [cmds, exts]);
  const sensors = useMemo(() => buildSensorLookup(sensorBindings), [sensorBindings]);
  const calls = useMemo(() => buildCommandCallMap(cmds, sensorBindings), [cmds, sensorBindings]);
  const dragging = useEditorStore(selectDragging);
  const settledIssues = useRef<PathIssue[]>([]);
  // messages name zones and endings in the editor's names, so Simple names rebuilds them.
  const simpleNames = useSettingsStore((s) => s.simpleNames);
  const drivetrain = useRobotStore((s) => s.config.drivetrainType);
  const issues = useMemo(() => {
    if (dragging) return settledIssues.current;
    const path: PathProject = {
      id: pathId ?? "path", name: name ?? "Path", createdAt: 0, updatedAt: 0,
      waypoints, maxV, maxA, maxC, fieldLen, fieldWid, rotTargets, constraintZones, endVel,
      origin, resetOdometry, avoidZones, disableZones, enableZones,
    };
    settledIssues.current = pathIssues(path, effects, sensors, defaultLang, calls, drivetrain);
    return settledIssues.current;
  }, [dragging, pathId, name, waypoints, maxV, maxA, maxC, fieldLen, fieldWid, rotTargets, constraintZones, endVel, origin, resetOdometry, effects, sensors, calls, defaultLang, avoidZones, disableZones, enableZones, simpleNames, drivetrain]);
  // how a differential drivetrain leaves its rest points is read off the plan
  // drawn for the path as it stands, so a landing plan updates these without
  // running the emitter again.
  const plan = useEditorStore((s) => s.plan != null && s.planStamp === currentEditorPlanStamp() ? s.plan : null);
  const settledDepartures = useRef<PathIssue[]>([]);
  const departures = useMemo(() => {
    if (dragging) return settledDepartures.current;
    settledDepartures.current = drivetrain === "differential" ? differentialDepartureIssues(waypoints, plan) : [];
    return settledDepartures.current;
  }, [dragging, drivetrain, waypoints, plan, simpleNames]);
  const allIssues = useMemo(() => departures.length ? [...issues, ...departures] : issues, [issues, departures]);
  const problemCount = usePathProblems(allIssues).length;

  // leaving the path saves it first; an invalid code draft keeps it open.
  useLeaveGuard(() => {
    flushSync(() => {
      if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
      flushCodeBuffers();
    });
    const editor = useEditorStore.getState();
    if (editor.codeBlocked) return false;
    editor.endGesture();
    editor.setPlaying(false);
    if (editor.dirty && editor.pathId && useProjectStore.getState().paths[editor.pathId]) return editor.saveProject();
    return true;
  });
  usePathExit(undefined, viewSession);
  const mirror = useCallback(() => {
    try {
      useEditorStore.getState().mirrorPath();
      setMirrorError(null);
    } catch (error) {
      setMirrorError(error instanceof Error ? error.message : String(error));
    }
  }, []);

  // each region keeps its element while what it shows is unchanged, so a
  // render for an edit or a plan reaches only the regions that changed.
  const empty = waypoints.length === 0;
  const header = useMemo(() => (
    <EditorHeader
      key={pathId}
      document={{ kind: "path", id: pathId }}
      title={name ?? "Path"}
      onRename={(name) => useEditorStore.getState().setPathName(name)} renameDisabled={codeInvalid} nameMaxLength={MAX_SETLIST_STRING_LENGTH}
      status={saveConflict ? "Path changed in another tab" : projectSaveLabel(dirty, saving)}
      actions={<>
        <PathSaveConflict />
        <Button aria-label="Mirror left/right" disabled={codeInvalid || empty} onClick={mirror} iconLeft={<Icon name="mirror-field" />}
          title="Mirror the path left/right across the field's long centerline">Mirror</Button>
        {mirrorError && <Modal title="Cannot mirror path" message={mirrorError} onClose={() => setMirrorError(null)}
          footer={<Button onClick={() => setMirrorError(null)}>Close</Button>} />}
      </>}
    />
  ), [pathId, name, codeInvalid, dirty, empty, mirror, mirrorError, saving, saveConflict]);
  const properties = useMemo(() => <PathPanel key={pathId} issues={allIssues} onShowCode={() => setMode("code")} />, [pathId, allIssues, setMode]);
  const code = useMemo(() => <PathCodeMode key={pathId} issues={allIssues} active={mode === "code"} onShowProperties={() => setMode("list")} />, [pathId, allIssues, mode, setMode]);
  const canvas = useMemo(() => <div data-testid="path-canvas" style={{ position: "absolute", inset: 0 }}>
    <CanvasStage viewSession={viewSession} tools />
    {codeInvalid && <CodeBlockedNote />}
  </div>, [codeInvalid, viewSession]);
  const overlay = useMemo(() => <>
    <PathToolbar />
    <div className="editor__status">
      <PathPlanStatus busy={editing.busy} unrouted={editing.unrouted}
        unroutedReason={editing.unroutedReason} blockedReason={editing.blockedReason} hasPack={hasPack}
        onReplan={editing.retry}
        onChoosePack={() => navigate({ view: "packs" })} />
    </div>
  </>, [editing.busy, editing.unrouted, editing.unroutedReason, editing.blockedReason, hasPack, editing.retry]);
  const timeline = useMemo(() => <PlaybackBar />, []);
  const codeDraft = useMemo(() => ({ blocked: codeBlocked, invalid: codeInvalid }), [codeBlocked, codeInvalid]);

  return (
    <EditorShell layoutKey="path" documentKind="path"
      codeDraft={codeDraft}
      header={header}
      mode={mode} onModeChange={setMode} codeRequest={codeRequest} listLabel="The path"
      codeBadge={problemCount}
      properties={properties}
      code={code}
      canvas={canvas}
      canvasOverlay={overlay}
      timeline={timeline}
    />
  );
}

/**
 * the plan's status over the field. It reads the plan's warnings and whether
 * the drawn plan is behind the path's inputs itself, so an edit or a plan
 * landing renders the status and not the page around it.
 */
function PathPlanStatus({ busy, blockedReason, ...status }: Omit<ComponentProps<typeof PlanStatus>, "stale" | "planning" | "warnings"> & { busy: boolean }) {
  // the stamp also reads the robot, the packs, the path's alliance and the commands.
  useRobotStore((s) => s.config);
  usePackStore((s) => s.packs);
  usePackStore((s) => s.activePackId);
  useProjectStore((s) => s.paths);
  useBindingsStore((s) => s.bindings.commands);
  const stale = useEditorStore((s) => isPlanStale(s.planStamp, currentEditorPlanStamp()));
  const warnings = useEditorStore((s) => s.plan?.warnings);
  return <PlanStatus {...status} warnings={warnings} stale={stale} planning={busy || (stale && !blockedReason)} blockedReason={blockedReason} />;
}
