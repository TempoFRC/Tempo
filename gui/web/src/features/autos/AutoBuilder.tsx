// the auto (Setlist) editor on the shared layout.
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { canSaveWorkspaceEdits, useBindingsStore } from "../bindings/bindingsStore";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { EditorShell, useEditorMode } from "../../app/EditorShell";
import { navigate } from "../../app/router";
import { useLeaveGuard } from "../../app/leaveGuard";
import { activateDocument, useEditorDocument } from "../../app/editorDocuments";
import { selectDragging, useEditorStore } from "../paths/pathEditorStore";
import { connectorWarning } from "../paths/planWarnings";
import { projectSaveLabel, useProjectStore } from "../../workspace/projectStore";
import { plannedPlan, useAutoEditorStore, type PlanWrite } from "./autoEditorStore";
import { createPlanMemo, planInputsKey, type PlanOutcome } from "./planMemo";
import { plannedPathLimits } from "../robot/runtimeLimits";
import { useRobotStore } from "../robot/robotStore";
import { drivetrainPlanInputs } from "../robot/mecanum";
import { useSettingsStore } from "../settings/settingsStore";
import { autosRegister } from "../robotCode/destinations";
import { AutoCodeMode } from "./AutoCodeMode";
import { AutoCanvas } from "../../canvas/AutoCanvas";
import type { FieldViewSession } from "../../canvas/view/useFieldView";
import { AutoPanel } from "./AutoPanel";
import { StepsSection } from "./StepsSection";
import { graphNode } from "./StepCanvas";
import { AutoToolbar, EditingStatus } from "./AutoFieldControls";
import { AutoPathField } from "./AutoPathEditing";
import { usePlanner } from "../../planner/plannerContext";
import { invalidateActivePackLoad, planPreviewRouted, previewFootprint, routedRequestFor } from "../../planner/routedPreviewCache";
import type { RoutedPlanInputs } from "../../planner/buildRoutedPlanRequest";
import type { PlanResult, RoutedPlanRequest } from "../../planner/types";
import { joinReachM } from "./flowJoins";
import { connectorJoin, flowDrives, type FlowDrive } from "./flowPlanning";
import { buildEffectMap } from "../bindings/extensionResolve";
import { connectorExtension, runFootprintGroups, runSteps } from "./runFootprint";
import { PlanStatus } from "../../planner/PlanStatus";
import { createPreviewScheduler } from "../../planner/previewScheduler";
import { usePackStore, selectActivePack, selectActivePackDoc, packDocView } from "../packs/packStore";
import { MAX_SETLIST_STRING_LENGTH, findNode, innerNodes, isRunPlanKey, isRunStep, isToPathId, runPathId, runPlanKey, type SetlistNode } from "./tree";
import { toStepPaths, toSteps } from "./toStep";
import { usePoseStore } from "../poses/poseStore";
import { countIssues, validateAuto } from "./validate";
import { loadNoteIssues } from "./loadNotes";
import { exportBlockers as codeExportBlockers } from "../../code/exportIssues";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { summarizeSetlistRoute, type FlowLink, type RouteConnection, type SetlistRouteLookup } from "./routeSummary";
import { pathRoute } from "./pathRoute";
import { connectorKey, isConnectorKey } from "./connectors";
import { connectorInputs, planConnector } from "./connectorPlanning";
import { flushSync } from "react-dom";
import { flushCodeBuffers } from "../../code/useCodeBuffer";
import { AUTO_DOCUMENT } from "./autoDocument";
import { CodeBlockedNote } from "../../components/code/CodeBlockedNote";
import { EditorHeader } from "../../components/layout/EditorHeader";
import { autoPreviewAlliance, pathInAlliance } from "../../planner/allianceFrame";

import { observePractice, practiceGeneration, practiceSignal, type PracticeSignal } from "../../tutorial/signals";
import { practiceStamp } from "../../tutorial/practiceWorkspace";
import { practiceRealm } from "../../workspace/activity";

const AUTOSAVE_MS = 600;
const NO_CONNECTIONS: readonly RouteConnection[] = [];
const NO_FLOWS: readonly FlowLink[] = [];

function referencedPathIds(
  root: SetlistNode,
  autos: Record<string, { root: Extract<SetlistNode, { kind: "group" }> }>,
  seen = new Set<string>(),
  out = new Set<string>(),
): string[] {
  if (isRunStep(root)) out.add(runPathId(root));
  else if (root.kind === "setlist" && !seen.has(root.setlistId)) {
    const r = autos[root.setlistId]?.root;
    if (r) referencedPathIds(r, autos, new Set(seen).add(root.setlistId), out);
  } else if (root.kind === "group" || root.kind === "check") {
    innerNodes(root).forEach((c) => referencedPathIds(c, autos, seen, out));
  }
  return [...out];
}

/**
 * write the open auto's edits that still wait for the autosave. A workspace
 * replacement takes the page down too, and the auto it replaces keeps its
 * saved state.
 */
function savePendingEdits(autoId: string): void {
  if (!canSaveWorkspaceEdits()) return;
  const editor = useAutoEditorStore.getState();
  if (editor.dirty && editor.auto?.id === autoId) editor.save();
}

/** how long an auto pass may run before it is abandoned and the pass waiting after it starts. */
const PASS_ABANDON_MS = 5000;

export function AutoBuilder() {
  const [viewSession] = useState<FieldViewSession>(() => ({}));
  const [mode, setMode, codeRequest] = useEditorMode("auto");
  const saving = useProjectStore((s) => s.saving.autos);
  const [unrouted, setUnrouted] = useState(false);
  const [planWarnings, setPlanWarnings] = useState<string[]>([]);
  const [planning, setPlanning] = useState(false);
  const [unroutedReason, setUnroutedReason] = useState<string | undefined>(undefined);
  const [blockedReason, setBlockedReason] = useState<string | undefined>(undefined);
  const planSeq = useRef(0);
  const [planMemo] = useState(createPlanMemo);
  const acceptedPractice = useRef<{
    report: Extract<PracticeSignal, { kind: "auto-plan" }>;
    inputs: ReturnType<typeof useAutoEditorStore.getState>;
  } | null>(null);
  const timeline = useAutoEditorStore((s) => s.timeline);
  useEffect(() => {
    const accepted = acceptedPractice.current, current = useAutoEditorStore.getState();
    if (!practiceRealm() || !accepted || accepted.report.generation !== practiceGeneration()
      || accepted.report.stamp !== practiceStamp()) return;
    const inputs = accepted.inputs;
    // A rebuilt timeline can reuse acceptance only while all planning inputs remain the same.
    if (inputs.auto === current.auto && inputs.plans === current.plans && inputs.connections === current.connections
      && inputs.livePaths === current.livePaths) practiceSignal({ ...accepted.report, timeline });
  }, [timeline]);
  const screen = useEditorStore((s) => s.screen);
  const id = screen.view === "auto" ? screen.id : undefined;
  const resume = screen.view === "auto" && screen.resume === true;
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const livePaths = useAutoEditorStore((s) => s.livePaths);
  // Preview paths and connecting drives use unsaved edits from livePaths.
  // Validation and code generation use saved paths.
  const planPaths = useMemo(() => {
    const live = [...livePaths].filter(([pathId]) => paths[pathId] != null);
    return live.length === 0 ? paths : { ...paths, ...Object.fromEntries(live) };
  }, [paths, livePaths]);
  // a command's Preview estimate times the steps that have none of their own.
  const commands = useBindingsStore((s) => s.bindings.commands);
  useEffect(() => { useAutoEditorStore.getState().rebuildTimeline(); }, [planPaths, autos, commands]);
  const dirty = useAutoEditorStore((s) => s.dirty);
  const auto = useAutoEditorStore((s) => s.auto);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  const editingStepId = useAutoEditorStore((s) => s.editingStepId);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const codeBlocked = useAutoEditorStore((s) => s.codeBlocked);
  // a step added, or Enter on a step in the graph, asks for its settings: Properties shows them.
  const focusStepId = useAutoEditorStore((s) => s.focusStepId);
  useEffect(() => { if (focusStepId && mode === "code") setMode("list"); }, [focusStepId, mode, setMode]);
  const drivetrainType = useRobotStore((s) => s.config.drivetrainType);
  const trackWidth = useRobotStore((s) => s.config.trackWidth);
  const robot = useRobotStore((s) => s.config);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const bindingSensors = useBindingsStore((s) => s.bindings.sensors);
  const sensors = useMemo(() => buildSensorLookup(bindingSensors), [bindingSensors]);
  const defaultLang = useSettingsStore((s) => s.defaultLang);
  const packStamp = usePackStore((s) => { const p = selectActivePack(s); return p ? `${p.id}:${p.updatedAt}` : "none"; });
  const packDoc = usePackStore(selectActivePackDoc);
  const pack = useMemo(() => packDoc ? packDocView(packDoc) : null, [packDoc]);
  const planner = usePlanner();
  const plannerRef = useRef(planner);
  plannerRef.current = planner;
  const root = auto?.root;
  const alliance = useMemo(() => root ? autoPreviewAlliance(root, {
    pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root,
  }) : "blue", [root, paths, autos]);
  const frameKey = JSON.stringify([alliance, pack?.fieldCenter, pack?.fieldLen, pack?.fieldWid, pack?.symmetry]);
  const previousFrame = useRef(frameKey);
  useEffect(() => {
    if (previousFrame.current === frameKey) return;
    previousFrame.current = frameKey;
    const editor = useAutoEditorStore.getState();
    editor.setPlaying(false);
    // a live plan is in the old frame too.
    for (const id of editor.livePlanned.keys()) editor.setLivePlan(id, null);
    for (const id of useAutoEditorStore.getState().plans.keys()) editor.setPlan(id, null);
  }, [frameKey]);

  // a connecting drive plans at the robot's default limits, which the join
  // into its route prices
  const connectorTopMps = useSettingsStore((s) => plannedPathLimits(s, robot).maxV);
  const connectorAccelMps2 = useSettingsStore((s) => plannedPathLimits(s, robot).maxA);
  // connecting drives after a Check are predicted from the side the step bar previews.
  const branchPreview = useAutoEditorStore((s) => s.branchPreview);
  const routeLookup = useMemo((): (SetlistRouteLookup & { hostSetlistId: string }) | null => auto ? {
    hostSetlistId: auto.id,
    branch: (checkId: string) => branchPreview[checkId] ?? "yes",
    composerRoute: (composerId) => pathRoute(paths[composerId]),
    setlistRoot: (setlistId) => autos[setlistId]?.root,
    namedCommands: buildNamedCommandLookup(bindingCommands),
    allianceGeometry: pack ?? undefined,
    differential: drivetrainType === "differential",
    joinReachM: joinReachM(robot),
    connectorTopMps,
  } : null, [auto, paths, autos, bindingCommands, pack, drivetrainType, robot, connectorTopMps, branchPreview]);
  // command code names are checked in the team's language; Code mode checks
  // whichever language it shows.
  // what the load left out of the saved auto shows on the steps it concerns, beside what validation finds.
  // Messages name steps in the editor's names, so Simple names rebuilds them.
  const simpleNames = useSettingsStore((s) => s.simpleNames);
  // autos on the chooser register by name, which two autos can't share.
  const chooser = useSettingsStore((s) => autosRegister(s.robotCode[s.defaultLang], s.defaultLang));
  // a drive's own command is noted where its footprint gives the run other legs than the path's, which the preview plans with.
  const footprintEffects = useMemo(() => buildEffectMap(bindingCommands, robot.extensions ?? []), [bindingCommands, robot.extensions]);
  const issues = useMemo(() => auto && routeLookup ? [...validateAuto(auto.root, {
    ...routeLookup, language: defaultLang, setlistName: (setlistId) => autos[setlistId]?.name,
    composerPath: (composerId) => paths[composerId], sensors, effects: footprintEffects,
    ...(chooser ? { registeredAutos: Object.values({ ...autos, [auto.id]: auto }) } : {}),
  }), ...loadNoteIssues(auto.id).filter((note) => findNode(auto.root, note.nodeId) != null)] : [],
  [auto, routeLookup, robot, autos, paths, sensors, defaultLang, simpleNames, chooser, footprintEffects]);
  // the Code tab counts what stops the code; each step's own show in its Needs attention.
  const blockerCount = useMemo(() => countIssues(codeExportBlockers(issues)), [issues]);
  const routeSummary = useMemo(() => {
    if (!auto || !routeLookup) return null;
    const lookup = planPaths === paths ? routeLookup : { ...routeLookup, composerRoute: (composerId: string) => pathRoute(planPaths[composerId]) };
    return summarizeSetlistRoute(auto.root, lookup);
  }, [auto, routeLookup, planPaths, paths]);
  // each drive-to step's leg as a path from where the step before leaves the robot, which the
  // preview plans, draws and times as it does a path's.
  // a leg is named by its target, which a linked step names by its saved waypoint.
  const poses = usePoseStore((s) => s.poses);
  const toPaths = useMemo(() => root && routeSummary
    ? toStepPaths(routeSummary.toLegs, toSteps(root, (setlistId) => autos[setlistId]?.root), routeSummary.toField)
    : new Map<string, never>(), [root, routeSummary, autos, poses]);
  useEffect(() => { useAutoEditorStore.getState().setToPaths(toPaths); }, [toPaths]);
  const drivePaths = useMemo(() => toPaths.size === 0 ? planPaths : { ...planPaths, ...Object.fromEntries(toPaths) }, [planPaths, toPaths]);
  const connections = routeSummary?.connections ?? NO_CONNECTIONS;
  const flows = routeSummary?.flows ?? NO_FLOWS;
  const assumedJoins = routeSummary?.assumedJoins;
  useEffect(() => { useAutoEditorStore.getState().setConnections(connections, assumedJoins); }, [connections, assumedJoins]);

  // leaving the auto, however the page is left or another auto opened in its
  // place, writes its pending edits first. A workspace import loads the auto
  // again from the new workspace, and closes it when that has none by its id;
  // the edits of a copy from the old workspace are not written over it.
  const generation = useProjectStore((s) => s.generation);
  useEffect(() => {
    if (!id || !useProjectStore.getState().autos[id]) { navigate({ view: "home" }, { leave: false }); return; }
    useAutoEditorStore.getState().loadAuto(id, { resume });
    return () => { if (useProjectStore.getState().generation === generation) savePendingEdits(id); };
  }, [id, resume, generation]);

  useEffect(() => {
    if (!dirty) return;
    const h = setTimeout(() => useAutoEditorStore.getState().save(), AUTOSAVE_MS);
    return () => clearTimeout(h);
  }, [dirty, auto]);

  // a page closed or reloaded inside the autosave delay writes the pending edits first,
  // a Code view's buffered text among them.
  useEffect(() => {
    if (!id) return;
    const flush = () => { flushCodeBuffers(); savePendingEdits(id); };
    window.addEventListener("pagehide", flush);
    return () => window.removeEventListener("pagehide", flush);
  }, [id]);

  // undo, redo and the keys that edit the auto reach it through the page's one key listener.
  useEditorDocument("auto", AUTO_DOCUMENT);

  // The routed planner replans changed inputs (planMemo.ts); the field toolbar
  // can retry. As in the libraries, each path is planned with its own footprint
  // and each distinct run-command footprint, keyed by runPlanKey.
  // Requests run concurrently; setPlans commits all results together unless
  // a newer pass has started. Unsaved edits in planPaths update every dependent
  // drive, including connections to and from the path, and the toolbar outcome.
  // During a drag, the path preview shows each move while the toolbar suppresses
  // its updating indicator.
  const replan = useCallback(async () => {
    const generation = ++planSeq.current;
    const practice = practiceRealm() ? { generation: practiceGeneration(), stamp: practiceStamp() } : null;
    if (!root) { setPlanning(false); return; }
    const store = () => useAutoEditorStore.getState();
    planMemo.share([planner, robot, bindingCommands, pack, packStamp, alliance, drivetrainType, trackWidth,
      JSON.stringify(plannedPathLimits(useSettingsStore.getState(), robot))]);
    const commandLookup = buildNamedCommandLookup(bindingCommands);
    const effects = buildEffectMap(bindingCommands, robot.extensions ?? []);
    const steps = runSteps(root, (setlistId) => autos[setlistId]?.root);
    // a nested auto's first drive-to step has a leg for each place the auto runs at, beside the steps' own paths.
    const pathIds = [...new Set([...referencedPathIds(root, autos), ...toPaths.keys()])];
    // each drive in the order the toolbar reports it: its outcome when the
    // memo knows it, else the plan in flight with the store writes it makes
    // and what the memo keeps of it.
    type Planned = { outcome: PlanOutcome; writes: PlanWrite[]; remember?: () => void };
    const drives: { label: string; connector?: boolean; known?: PlanOutcome; planned?: Promise<Planned> }[] = [];
    const writes: PlanWrite[] = [];
    const blocked = (error: unknown): PlanOutcome => ({ blocked: error instanceof Error ? error.message : String(error) });
    const planned = new Set<string>();
    for (const pid of pathIds) {
      const p = drivePaths[pid];
      if (!p || p.waypoints.length < 2) {
        if (plannedPlan(store(), pid) != null) writes.push({ kind: "plan", key: pid, plan: null }, { kind: "stop" });
        continue;
      }
      planned.add(pid);
      const projected = pathInAlliance(p, alliance, pack ?? p);
      const request = {
        waypoints: projected.waypoints, maxV: p.maxV, maxA: p.maxA, maxC: p.maxC, rotTargets: projected.rotTargets,
        maxOmega: p.maxOmega, maxAlpha: p.maxAlpha, robotLimits: p.robotLimits,
        constraintZones: projected.constraintZones,
        endVel: projected.endVel, avoidZones: projected.avoidZones, disableZones: projected.disableZones, enableZones: projected.enableZones,
        ...drivetrainPlanInputs(robot), origin: projected.origin,
      };
      const inputs = planInputsKey(request);
      const known = planMemo.reuse(pid, inputs);
      if (known) { drives.push({ label: p.name, known }); continue; }
      drives.push({ label: p.name, planned: planPreviewRouted(planner, request).then(({ plan, routed, reason }): Planned => {
        const outcome: PlanOutcome = { ...(routed ? {} : { unrouted: { reason } }), warnings: plan.warnings };
        return { outcome, writes: [{ kind: "plan", key: pid, plan }],
          remember: () => planMemo.remember(pid, inputs, outcome, () => plannedPlan(store(), pid) === plan) };
      }, (error): Planned => ({ outcome: blocked(error),
        writes: [{ kind: "plan", key: pid, plan: null }, { kind: "stop" }] })) });
    }
    const footprintGroups = runFootprintGroups(steps, drivePaths, commandLookup, effects);
    // the connecting drive's planning context: the next path's alliance and
    // zones, and the footprint the run's own commands give the drive.
    const connectorContext = (connection: RouteConnection) => {
      const destination = planPaths[connection.composerId];
      const next = destination ? pathInAlliance(destination, alliance, pack ?? destination) : undefined;
      const routeStep = steps.get(connection.routeNodeId);
      return {
        origin: next?.origin ?? alliance,
        avoidance: next && { avoidZones: next.avoidZones, disableZones: next.disableZones, enableZones: next.enableZones },
        extension: routeStep ? connectorExtension(routeStep, commandLookup, effects) : null,
      };
    };
    // the drives that start or end moving through a join (flowPlanning.ts),
    // each planned once the drive before it hands over its exit.
    const reachM = joinReachM(robot);
    const intoRoute = (connection: RouteConnection & { from: NonNullable<RouteConnection["from"]> }) => {
      const destination = planPaths[connection.composerId];
      const entryJoin = destination ? pathRoute(pathInAlliance(destination, alliance, pack ?? destination))?.entryJoin : undefined;
      if (!entryJoin) return null;
      const routeStep = steps.get(connection.routeNodeId);
      // only a command before the route's first leg holds the drive to its
      // start at rest (the bindings' firstLegRunsBefore); one before the
      // whole run does not
      const runsBefore = entryJoin.runsBefore || !!routeStep?.commands?.some((command) => command.phase === "before"
        && !!command.commandId && command.leg !== undefined && command.leg === entryJoin.firstLegId);
      return connectorJoin(connection, { next: entryJoin, topMps: connectorTopMps, accelMps2: connectorAccelMps2,
        differential: drivetrainType === "differential", reachM, runsBefore });
    };
    const flowing = flowDrives(flows, connections, intoRoute);
    const runLegsOf = new Map(footprintGroups.flatMap((group) => group.nodeIds.map((id) => [id, group.legs] as const)));
    const flowInputs = (drive: FlowDrive): RoutedPlanInputs | null => {
      if (drive.connection) return connectorInputs(drive.connection, connectorContext(drive.connection));
      const step = drive.stepId ? steps.get(drive.stepId) : undefined;
      const p = step ? drivePaths[runPathId(step)] : undefined;
      if (!p || p.waypoints.length < 2) return null;
      const projected = pathInAlliance(p, alliance, pack ?? p);
      const legs = runLegsOf.get(drive.stepId!);
      return {
        ...(legs ? { footprint: previewFootprint(projected.waypoints, effects, legs) } : {}),
        waypoints: projected.waypoints, maxV: p.maxV, maxA: p.maxA, maxC: p.maxC, rotTargets: projected.rotTargets,
        maxOmega: p.maxOmega, maxAlpha: p.maxAlpha, robotLimits: p.robotLimits,
        constraintZones: projected.constraintZones,
        endVel: projected.endVel, avoidZones: projected.avoidZones, disableZones: projected.disableZones, enableZones: projected.enableZones,
        ...drivetrainPlanInputs(robot), origin: projected.origin,
      };
    };
    // the drives to a start that a join falling to rest asks for, by the
    // route they lead into (FlowDrive.restFrom), and the connections they add
    const late: RouteConnection[] = [];
    const lateResults = new Map<string, Promise<{ plan: PlanResult | null; planned: Planned }>>();
    const planLate = (route: FlowDrive): Promise<{ plan: PlanResult | null; planned: Planned }> => {
      const known = lateResults.get(route.key);
      if (known) return known;
      const rest = route.restFrom!;
      const located = { ...rest, from: rest.from! };
      const key = connectorKey(rest.nodeId);
      late.push(rest);
      const result = (async (): Promise<{ plan: PlanResult | null; planned: Planned }> => {
        try {
          const decision = intoRoute(located);
          const routeInputs = flowInputs({ key: route.key, stepId: route.stepId });
          const next = decision?.flows && routeInputs ? routedRequestFor(routeInputs) : undefined;
          const ask = connectorInputs(located, { ...connectorContext(rest),
            ...(next ? { flowOut: { capMps: decision!.capMps, next } } : {}) });
          const askKey = planInputsKey(ask);
          const reused = planMemo.reuse(key, askKey);
          if (reused) return { plan: plannedPlan(store(), key) ?? null, planned: { outcome: reused, writes: [] } };
          const { plan, routed, reason } = await planPreviewRouted(planner, ask);
          const outcome: PlanOutcome = { ...(routed ? {} : { unrouted: { reason } }), warnings: plan.warnings };
          return { plan, planned: { outcome, writes: [{ kind: "plan", key, plan }],
            remember: () => planMemo.remember(key, askKey, outcome, () => plannedPlan(store(), key) === plan) } };
        } catch (error) {
          return { plan: null, planned: { outcome: blocked(error), writes: [{ kind: "plan", key, plan: null }, { kind: "stop" }] } };
        }
      })();
      lateResults.set(route.key, result);
      return result;
    };
    const flowResults = new Map<string, Promise<{ plan: PlanResult | null; planned: Planned }>>();
    // a step that runs at two places in the auto has one plan key, so a chain
    // can come back to a drive it is still planning: that drive's entry reads
    // as none
    const starting = new Set<string>();
    const planFlow = (key: string): Promise<{ plan: PlanResult | null; planned: Planned }> => {
      const known = flowResults.get(key);
      if (known) return known;
      if (starting.has(key)) return Promise.resolve({ plan: null, planned: { outcome: {}, writes: [] } });
      starting.add(key);
      const drive = flowing.get(key)!;
      const result = (async (): Promise<{ plan: PlanResult | null; planned: Planned }> => {
        const failed = (error: unknown) => ({ plan: null, planned: { outcome: blocked(error),
          writes: [{ kind: "plan", key, plan: null }, { kind: "stop" }] as PlanWrite[] } });
        let inputs: RoutedPlanInputs | null;
        try { inputs = flowInputs(drive); } catch (error) { return failed(error); }
        if (!inputs) return { plan: null, planned: { outcome: {}, writes: [{ kind: "plan", key, plan: null }] } };
        const before = drive.entryFrom && flowing.has(drive.entryFrom) ? (await planFlow(drive.entryFrom)).plan : null;
        let entry = before?.exit;
        // a route before that was to flow in ends at rest after all: the
        // binding's join test at rest drives to this start first
        if (before && !entry && drive.restFrom?.from) entry = (await planLate(drive)).plan?.exit;
        let next: RoutedPlanRequest | undefined;
        const after = drive.flowOut ? flowing.get(drive.flowOut.nextKey) : undefined;
        try {
          const nextInputs = after ? flowInputs(after) : null;
          next = nextInputs ? routedRequestFor(nextInputs) : undefined;
        } catch {
          next = undefined;
        }
        const ask: RoutedPlanInputs = { ...inputs, ...(entry ? { entry } : {}),
          ...(drive.flowOut && next ? { flowOut: { capMps: drive.flowOut.capMps, next, withEntry: !!drive.connection } } : {}) };
        // a path step that neither starts nor ends moving after all drives its path's plan
        if (!ask.entry && !ask.flowOut && drive.stepId && !runLegsOf.has(drive.stepId)) {
          return { plan: null, planned: { outcome: {}, writes: [{ kind: "plan", key, plan: null }] } };
        }
        const askKey = planInputsKey(ask);
        const reused = planMemo.reuse(key, askKey);
        if (reused) return { plan: plannedPlan(store(), key) ?? null, planned: { outcome: reused, writes: [] } };
        try {
          const { plan, routed, reason } = await planPreviewRouted(planner, ask);
          const outcome: PlanOutcome = { ...(routed ? {} : { unrouted: { reason } }), warnings: plan.warnings };
          return { plan, planned: { outcome, writes: [{ kind: "plan", key, plan }],
            remember: () => planMemo.remember(key, askKey, outcome, () => plannedPlan(store(), key) === plan) } };
        } catch (error) {
          return failed(error);
        }
      })();
      flowResults.set(key, result);
      return result;
    };
    for (const drive of flowing.values()) {
      planned.add(drive.key);
      const step = drive.stepId ? steps.get(drive.stepId) : undefined;
      const label = drive.connection ? `Drive to ${drive.connection.toName}'s start` : drivePaths[step ? runPathId(step) : ""]?.name ?? "Path";
      drives.push({ label, connector: !!drive.connection, planned: planFlow(drive.key).then((result) => result.planned) });
      if (drive.restFrom) {
        // settled once the route's own plan knows whether it needed the drive
        drives.push({ label: `Drive to ${drive.restFrom.toName}'s start`, connector: true,
          planned: planFlow(drive.key).then(() => lateResults.get(drive.key)?.then((result) => result.planned)
            ?? { outcome: {}, writes: [] }) });
      }
    }
    // each other footprint a path's runs drive with, planned once for the steps that drive with it.
    const runKeys = new Set<string>([...flowing.keys()].filter(isRunPlanKey));
    for (const group of footprintGroups) {
      const p = drivePaths[group.pathId];
      if (!p || p.waypoints.length < 2) continue;
      const keys = group.nodeIds.map(runPlanKey).filter((key) => !flowing.has(key));
      if (keys.length === 0) continue;
      keys.forEach((key) => runKeys.add(key));
      const projected = pathInAlliance(p, alliance, pack ?? p);
      const request = {
        footprint: previewFootprint(projected.waypoints, effects, group.legs),
        waypoints: projected.waypoints, maxV: p.maxV, maxA: p.maxA, maxC: p.maxC, rotTargets: projected.rotTargets,
        maxOmega: p.maxOmega, maxAlpha: p.maxAlpha, robotLimits: p.robotLimits,
        constraintZones: projected.constraintZones,
        endVel: projected.endVel, avoidZones: projected.avoidZones, disableZones: projected.disableZones, enableZones: projected.enableZones,
        ...drivetrainPlanInputs(robot), origin: projected.origin,
      };
      const memoKey = `${group.pathId}\n${JSON.stringify(group.legs)}`;
      const inputs = `${planInputsKey(request)}\n${JSON.stringify(keys)}`;
      planned.add(memoKey);
      const known = planMemo.reuse(memoKey, inputs);
      if (known) { drives.push({ label: p.name, known }); continue; }
      drives.push({ label: p.name, planned: planPreviewRouted(planner, request).then(({ plan, routed, reason }): Planned => {
        const outcome: PlanOutcome = { ...(routed ? {} : { unrouted: { reason } }), warnings: plan.warnings };
        return { outcome, writes: keys.map((key): PlanWrite => ({ kind: "plan", key, plan })),
          remember: () => planMemo.remember(memoKey, inputs, outcome, () => keys.every((key) => plannedPlan(store(), key) === plan)) };
      }, (error): Planned => ({ outcome: blocked(error),
        writes: [...keys.map((key): PlanWrite => ({ kind: "plan", key, plan: null })), { kind: "stop" }] })) });
    }
    // each other connecting drive with a known start, keyed by the step it belongs to.
    const connectorKeys = new Set<string>([...flowing.keys()].filter(isConnectorKey));
    for (const connection of connections) {
      const from = connection.from;
      if (!from) continue;
      const key = connectorKey(connection.nodeId);
      connectorKeys.add(key);
      if (flowing.has(key)) continue;
      const label = `Drive to ${connection.toName}'s start`;
      const context = connectorContext(connection);
      const inputs = `${JSON.stringify([connection, { ...context, avoidance: undefined }])}\n${planInputsKey(context.avoidance ?? {})}`;
      const known = planMemo.reuse(key, inputs);
      if (known) { drives.push({ label, connector: true, known }); continue; }
      drives.push({ label, connector: true, planned: planConnector(planner, { ...connection, from }, context).then(({ plan, routed, reason }): Planned => {
        const outcome: PlanOutcome = { ...(routed ? {} : { unrouted: { reason } }), warnings: plan.warnings };
        return { outcome, writes: [{ kind: "plan", key, plan }],
          remember: () => planMemo.remember(key, inputs, outcome, () => plannedPlan(store(), key) === plan) };
      }, (error): Planned => ({ outcome: blocked(error), writes: [{ kind: "plan", key, plan: null }, { kind: "stop" }] })) });
    }
    const waiting = drives.some((drive) => drive.planned);
    if (waiting && !selectDragging(useEditorStore.getState())) setPlanning(true);
    const results = await Promise.all(drives.map((drive) => drive.planned));
    if (generation !== planSeq.current) return;
    let anyUnrouted = false;
    const reasons: string[] = [];
    const warnings: string[] = [];
    let blockedBy: string | undefined;
    drives.forEach(({ label, connector, known }, index) => {
      const outcome = known ?? results[index]!.outcome;
      // a connecting drive has no waypoints of its own to name.
      const own = (message: string) => `${label}: ${connector ? connectorWarning(message) : message}`;
      if (outcome.unrouted) {
        anyUnrouted = true;
        if (outcome.unrouted.reason) reasons.push(own(outcome.unrouted.reason));
      }
      warnings.push(...(outcome.warnings ?? []).map(own));
      if (outcome.blocked) blockedBy = own(outcome.blocked);
      if (results[index]) writes.push(...results[index]!.writes);
    });
    for (const connection of late) connectorKeys.add(connectorKey(connection.nodeId));
    writes.push({ kind: "dropPlans", drop: (key) => (isRunPlanKey(key) && !runKeys.has(key)) || (isConnectorKey(key) && !connectorKeys.has(key))
      || (isToPathId(key) && !planned.has(key)) });
    store().setPlans(writes);
    store().setConnections([...connections, ...late], assumedJoins);
    for (const result of results) result?.remember?.();
    planMemo.keep(new Set([...planned, ...connectorKeys]));
    setUnrouted(anyUnrouted);
    setPlanWarnings(warnings);
    setUnroutedReason(reasons.length > 0 ? reasons.join("\n") : undefined);
    setBlockedReason(blockedBy);
    setPlanning(false);
    if (practice) {
      const report = { kind: "auto-plan" as const, ...practice, timeline: store().timeline,
        routed: !anyUnrouted && !blockedBy && drives.length > 0, error: blockedBy ?? reasons.join("\n") };
      acceptedPractice.current = { report, inputs: store() };
      practiceSignal(report);
    }
  // the pack stamp is part of the key: a pack edit re-plans without changing the paths.
  // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [root, planPaths, drivePaths, autos, drivetrainType, trackWidth, packStamp, planner, robot, bindingCommands, pack, alliance, connections, flows, assumedJoins, connectorTopMps, connectorAccelMps2]);

  // Input changes schedule a pass on the next task. Changes during a running
  // pass wait for it to commit, then plan from the latest inputs. This lets
  // intermediate results appear during a drag. After PASS_ABANDON_MS, a waiting
  // pass can supersede the running one; without a waiting pass, late results
  // still commit. Abandoning a pass clears shared in-flight requests so the
  // next pass can retry unanswered requests.
  const [passes] = useState(() => createPreviewScheduler((error) => console.error("Auto preview failed", error),
    { abandonAfterMs: PASS_ABANDON_MS, onAbandon: () => plannerRef.current.forgetInFlight?.() }));
  useEffect(() => {
    passes.schedule(() => replan());
    return () => passes.cancel();
  }, [replan, passes]);
  useEffect(() => observePractice((signal) => {
    if (signal.kind === "retry") { planMemo.clear(); invalidateActivePackLoad(planner); void replan(); }
  }), [replan, planMemo, planner]);
  // a pass planned for another auto, alliance frame, pack, planner or
  // workspace commits nothing, and neither does one that lands after the page
  // closes.
  useEffect(() => () => { planSeq.current += 1; }, [id, frameKey, packStamp, planner, generation]);

  // leaving the auto saves its pending edits first; a parked auto (openPathFromAuto) is already saved and stays as parked.
  useLeaveGuard(() => {
    // a code edit still inside its parse debounce lands in this auto before it closes.
    flushSync(() => {
      if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
      flushCodeBuffers();
    });
    const editor = useAutoEditorStore.getState();
    if (editor.codeBlocked) return false;
    if (editor.dirty && editor.auto && useProjectStore.getState().autos[editor.auto.id]) editor.save();
    return true;
  });
  const latest = useRef({ replan });
  latest.current = { replan };

  // a drive's path is edited in place only after Edit path here; selecting a step never starts it.
  const selectedNode = auto && selectedId ? findNode(auto.root as SetlistNode, selectedId) : null;
  const editedNode = editingStepId === selectedId && selectedNode?.kind === "composer" && paths[selectedNode.composerId] ? selectedNode : null;
  const editedPath = editedNode ? editedNode.composerId : null;
  const editedStep = editedNode ? editedNode.id : null;
  const focusedResume = useRef<string | null>(null);
  useEffect(() => {
    if (!resume || !id || auto?.id !== id || focusedResume.current === id) return;
    focusedResume.current = id;
    activateDocument("auto");
    if (selectedId) graphNode(selectedId)?.focus({ preventScroll: true });
  }, [resume, id, auto?.id, selectedId]);
  const finishPathEditing = useCallback(() => {
    flushSync(() => {
      if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
    });
    const editor = useEditorStore.getState();
    editor.endGesture();
    if (editor.dirty && !editor.saveProject()) return;
    flushSync(() => {
      editor.setPlaying(false);
      editor.select(null); editor.selectRot(null); editor.selectZone(null); editor.selectHook(null); editor.setHover(null);
      useAutoEditorStore.getState().finishPathEditing();
    });
    activateDocument("auto");
    const selected = useAutoEditorStore.getState().selectedNodeId;
    const target = selected ? graphNode(selected) : null;
    target?.focus({ preventScroll: true });
    if (!target || document.activeElement !== target)
      document.querySelector<HTMLElement>('[data-testid="auto-canvas"]')?.focus({ preventScroll: true });
  }, []);

  // each region keeps its element while what it shows is unchanged, so a
  // render for a pass or a live plan reaches only the regions that changed.
  const header = useMemo(() => (
    <EditorHeader key={id} document={{ kind: "auto", id }} title={auto?.name ?? "Auto"}
      onRename={(name) => useAutoEditorStore.getState().setAutoField({ name })} renameDisabled={codeInvalid} nameMaxLength={MAX_SETLIST_STRING_LENGTH}
      status={projectSaveLabel(dirty, saving)} />
  ), [id, auto?.name, dirty, codeInvalid, saving]);
  const properties = useMemo(() => <AutoPanel key={auto?.id} issues={issues} editedStep={editedNode} onFinishEditing={finishPathEditing}
    shown={mode === "list"} />, [auto?.id, issues, editedNode, finishPathEditing, mode]);
  const code = useMemo(() => <AutoCodeMode key={auto?.id} issues={issues} active={mode === "code"}
    onFix={(nodeId) => { useAutoEditorStore.getState().selectNode(nodeId); setMode("list"); }} />, [auto?.id, issues, mode, setMode]);
  const canvas = useMemo(() => <div data-testid="auto-builder" style={{ position: "absolute", inset: 0 }}>
    {editedPath && editedStep
      ? <AutoPathField key={`${editedStep}:${editedPath}`} pathId={editedPath} stepId={editedStep} alliance={alliance}
        viewSession={viewSession} onDone={finishPathEditing} />
      : <AutoCanvas viewSession={viewSession} />}
    {codeInvalid && <CodeBlockedNote />}
  </div>, [editedPath, editedStep, alliance, codeInvalid, viewSession, finishPathEditing]);
  const editedName = editedPath ? paths[editedPath]?.name ?? "Path" : null;
  const overlay = useMemo(() => <>
    <AutoToolbar />
    {editedName && <EditingStatus name={editedName} onDone={finishPathEditing} />}
    <div className="editor__status">
      <PlanStatus warnings={planWarnings} stale={false} planning={planning} unrouted={unrouted} unroutedReason={unroutedReason}
        blockedReason={blockedReason} hasPack={packStamp !== "none"}
        onReplan={() => { planMemo.clear(); invalidateActivePackLoad(planner); void latest.current.replan(); }}
        onChoosePack={() => { useAutoEditorStore.getState().save(); navigate({ view: "packs" }); }} />
    </div>
  </>, [editedName, finishPathEditing, planWarnings, planning, unrouted, unroutedReason, blockedReason, packStamp, planMemo, planner]);
  const steps = useMemo(() => <StepsSection blocked={Boolean(blockedReason)} />, [blockedReason]);
  const codeDraft = useMemo(() => ({ blocked: codeBlocked, invalid: codeInvalid }), [codeBlocked, codeInvalid]);

  return (
    <EditorShell layoutKey="auto" documentKind="auto"
      codeDraft={codeDraft}
      header={header}
      mode={mode} onModeChange={setMode} codeRequest={codeRequest} listLabel="Steps"
      codeBadge={blockerCount}
      properties={properties} holdProperties={false}
      code={code}
      canvas={canvas}
      canvasOverlay={overlay}
      timeline={steps}
    />
  );
}
