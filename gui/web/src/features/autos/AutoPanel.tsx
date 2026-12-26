// the Properties tab of the auto: a head naming what it shows, then its
// sections. With nothing selected it is the auto's start; a selected step
// shows its own settings by kind; while a drive's path is edited in place it
// is that path and its selected waypoint. Mirror, Duplicate and Remove act on
// the selected step from the head.
import { useId, useLayoutEffect, useMemo, useRef, useState, type ReactNode, type SyntheticEvent } from "react";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildEffectMap } from "../bindings/extensionResolve";
import { DOCUMENT_ATTRIBUTE } from "../../app/editorDocuments";
import { PanelNote, PanelRow, PanelSection } from "../../components/panel/RightPanel";
import { Select } from "../../components/form/Select";
import { NumberField } from "../../components/form/NumberField";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { WaypointInspector } from "../paths/WaypointInspector";
import { WaypointList } from "../paths/WaypointList";
import { AutoWaypointContext } from "../paths/AutoWaypointContext";
import { fmtXY, waypointLabel } from "../paths/pathFormat";
import { LANDMARK_DESTINATION_ISSUE, nextPoseName, sortedPoses, usePoseStore, type WaypointPose } from "../poses/poseStore";
import { WaypointNameField } from "../poses/WaypointNameField";
import { firstAutoPath, headingInAlliance, oppositeAlliance } from "../../planner/allianceFrame";
import { startSpot } from "../../canvas/autoStepMarkers";
import { useMeasurements } from "../../units/useMeasurements";
import { useNames } from "../../vocabulary/names";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import { ALLIANCE_OPTIONS, GROUP_DESC, NO_COMMANDS_OPTION, useGroupLabel } from "./labels";
import { codeOnlyOf, findNode, findParent, nodeId, sideSteps, toLegacyAutoNode, type CheckCondition, type CheckLane, type CheckNode,
  isRunStep, stepCommandId, toPathId, type GroupNode, type RunStep, type SetlistGroupType, type SetlistNode, type ToNode } from "./tree";
import { newTarget } from "./AddStepMenu";
import { MIN_BIAS_REACH_M, validBias } from "../paths/bias";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { RemoveButton } from "../../components/RemoveButton";
import { issueLines, type AutoError } from "./validate";
import { referenceCycle } from "./linearize";
import { DriveEnding } from "./DriveEnding";
import { StepRunCommands, useStepCommandCount } from "./RunCommandsList";
import { canMirror, useFlip } from "./useFlip";
import { openPathFromAuto, openScreen } from "./openScreen";
import { useAutoWaypoints } from "./AutoPathEditing";
import { useAutoAlliance, useStepStyles } from "./stepDescribe";
import { useAutoSchedule } from "./useAutoSchedule";
import { startingStepId } from "./stepStyle";
import { autosDriving, extensionWords, runExtensions } from "./autoUses";
import { connectionNote } from "./connectors";
import { addCodeToLibrary, codeOnlyWhat } from "./codeOnlySteps";
import { firstNumbered, kindWord, stepSpanText, useStepName } from "./stepNames";
import { useKeybindStore, withKey, allDefault } from "../keybinds/keybindStore";
import "../paths/pathPanel.css";
import "../paths/pathProperties.css";
import "./stepInspector.css";
import "./autoPanel.css";

const DRIVE_WORDS = { drivetrain: "Drives the robot", none: "Not used", unknown: "Not specified" } as const;
const EFFECT_WORDS = { none: "No change", set: "Extends until another command changes it", clear: "Returns to bumper size", transient: "Extends while it runs" } as const;
/** the match time a check tests when Match time is picked: partway through the autonomous period, so either side can run. */
const MATCH_TIME_DEFAULT = 10;
/** the path select's option that makes a new path; path ids never take this form. */
const NEW_PATH = "::new-path";

/** the first control of the selected step's settings, which a new step's focus lands on. */
function firstControl(container: HTMLElement | null): HTMLElement | null {
  return container?.querySelector<HTMLElement>('[role="combobox"]:not([disabled]), input:not([disabled]), select:not([disabled])')
    ?? container?.querySelector<HTMLElement>("button:not([disabled])") ?? null;
}

export function AutoPanel({ issues, editedStep, onFinishEditing, shown = true }: {
  issues: readonly AutoError[];
  /** whether Properties shows; a step's focus request waits for it. */
  shown?: boolean;
  /** the drive step whose path is edited in place, or null. */
  editedStep: Extract<SetlistNode, { kind: "composer" }> | null;
  onFinishEditing: () => void;
}) {
  const auto = useAutoEditorStore((s) => s.auto);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  if (!auto) return null;
  if (editedStep) return <EditingPanel step={editedStep} issues={issues} onFinish={onFinishEditing} shown={shown} />;
  const node = selectedId ? findNode(auto.root as SetlistNode, selectedId) : null;
  if (!node || node.id === auto.root.id) return <AutoSettings />;
  return <StepPanel key={node.id} node={node} issues={issues} shown={shown} />;
}

/** the head: a muted kind line over the name, and the actions at the right. */
function Head({ kind, name, actions }: { kind: string; name: string; actions?: ReactNode }) {
  return <div className="path-panel__head path-panel__head--plain" data-testid="auto-panel-head">
    <div className="path-panel__title">
      <span className="path-panel__kind" data-testid="auto-panel-kind">{kind}</span>
      <h2 className="path-panel__name">{name}</h2>
    </div>
    {actions}
  </div>;
}

/** what the auto starts with: its first path, where it starts, its alliance and that path's Reset odometry. */
function AutoSettings() {
  const auto = useAutoEditorStore((s) => s.auto)!;
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const drives = useAutoEditorStore((s) => s.timeline.drives);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const units = useSettingsStore((s) => s.units);
  const measure = useMeasurements();
  const alliance = useAutoAlliance();
  const lookups = useMemo(() => ({ pathById: (id: string) => paths[id], setlistRoot: (id: string) => autos[id]?.root }), [paths, autos]);
  const startId = useMemo(() => startingStepId(auto.root, lookups), [auto.root, lookups]);
  const path = useMemo(() => firstAutoPath(auto.root, lookups), [auto.root, lookups]);
  const allianceName = ALLIANCE_OPTIONS.find((option) => option.value === alliance)?.label ?? "Blue";
  let body: ReactNode;
  if (!startId || !path) body = <PanelNote>No drive step.</PanelNote>;
  else {
    const first = path.waypoints[0];
    const planned = startSpot(path.id, drives);
    // the first path is never flipped, so its saved heading is the one the field draws; the plan gives any other.
    const fixed = typeof first.heading === "object" && "fixedRad" in first.heading ? first.heading.fixedRad : null;
    const angle = fixed ?? planned?.headingRad ?? null;
    const heading = fixed != null ? measure.format(fixed, "rad") : `Follows the path${angle != null ? ` · ${measure.format(angle, "rad")}` : ""}`;
    body = <>
      <PanelRow label="Path"><span className="auto-panel__text">{path.name}</span></PanelRow>
      <PanelRow label="Position"><span className="auto-panel__text auto-panel__mono">{fmtXY(first.x, first.y, units)}</span></PanelRow>
      <PanelRow label="Heading"><span className="auto-panel__text auto-panel__mono">{heading}</span></PanelRow>
      <PanelRow label="Alliance"><span className="auto-panel__text">{allianceName}</span></PanelRow>
      <PanelRow label={<span title={`Sets the robot's pose to the start when the auto begins. Saved on ${path.name}, so every auto that starts with it shares this.`}>Reset odometry</span>}>
        <input type="checkbox" className="path-settings__check" aria-label="Reset odometry" checked={path.resetOdometry ?? true} disabled={codeInvalid}
          onChange={(event) => { if (!useAutoEditorStore.getState().codeBlocked) useProjectStore.getState().updatePath(path.id, { resetOdometry: event.target.checked }); }} />
      </PanelRow>
    </>;
  }
  return <>
    <Head kind="Auto" name={auto.name} />
    <PanelSection title="Start" sectionId="auto.start" defaultOpen={false} testid="auto-start">{body}</PanelSection>
  </>;
}

/** a step's head and sections. While the code does not parse its settings are disabled with the reason. */
function StepPanel({ node, issues, shown }: { node: SetlistNode; issues: readonly AutoError[]; shown: boolean }) {
  const measure = useMeasurements();
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const focusStepId = useAutoEditorStore((s) => s.focusStepId);
  const paths = useProjectStore((s) => s.paths);
  const styles = useStepStyles();
  const schedule = useAutoSchedule()?.schedule;
  const stepName = useStepName();
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const libraryCommands = useMemo(() => Object.values(buildNamedCommandLookup(bindingCommands).byId), [bindingCommands]);
  const keybinds = useKeybindStore((s) => s.overrides);
  const { flip, modal } = useFlip();
  const ref = useRef<HTMLDivElement>(null);
  const holdId = useId();
  const own = useMemo(() => issues.filter((issue) => issue.nodeId === node.id), [issues, node.id]);
  const listed = useMemo(() => own.filter((issue) => issue.runCommand == null), [own]);

  useLayoutEffect(() => {
    if (!shown || !focusStepId || focusStepId !== node.id) return;
    firstControl(ref.current)?.focus();
    useAutoEditorStore.getState().clearFocusStep();
  }, [focusStepId, node.id, shown]);

  const numberOf = (id: string) => styles?.byId.get(id)?.number;
  const number = node.kind === "group" ? firstNumbered(node, numberOf) : numberOf(node.id);
  const span = stepSpanText(node, schedule);
  const kind = [kindWord(node), number != null ? `step ${number}` : null, codeOnlyOf(node, libraryCommands) ? "as code only" : null, span].filter(Boolean).join(" · ");
  const store = useAutoEditorStore.getState();
  const removeTitle = allDefault(["autos.delete"], keybinds) ? "Remove (⌫)" : withKey("Remove", "autos.delete", keybinds);
  const actions = <span className="auto-panel__actions">
    {canMirror(node, (id) => paths[id] != null) && <IconButton aria-label="Mirror step left/right" title="Mirror step left/right"
      disabled={codeInvalid} onClick={() => flip(node.id)}><Icon name="mirror-field" /></IconButton>}
    <IconButton aria-label="Duplicate step" title={withKey("Duplicate", "stepList.duplicate", keybinds)} disabled={codeInvalid}
      onClick={() => store.duplicateStep(node.id)}><Icon name="duplicate" /></IconButton>
    <IconButton aria-label="Remove step" title={removeTitle} disabled={codeInvalid}
      onClick={() => store.removeNodeAt(node.id)}><Icon name="trash" /></IconButton>
    {modal}
  </span>;
  // a field or menu opened before the code broke still fires its events; they stop here so they cannot replace the code text.
  const guard = (event: SyntheticEvent) => {
    if (!useAutoEditorStore.getState().codeBlocked) return;
    event.preventDefault();
    event.stopPropagation();
  };
  return <div ref={ref} className="auto-panel" data-step-panel data-step-editor data-step-inspector id={`step-inspector-${node.id}`}>
    <Head kind={kind} name={stepName(node)} actions={actions} />
    {listed.length > 0 && <PanelSection title="Needs attention" count={listed.length} sectionId="auto.attention" testid="step-issues">
      {issueLines(listed).map((line) => <p key={line.key} className="isec__error" role="alert">{measure.text(line.text)}</p>)}
    </PanelSection>}
    <fieldset className="auto-panel__settings" aria-label={`${kindWord(node)} settings`} disabled={codeInvalid}
      title={codeInvalid ? DRAFT_HOLD.edit : undefined} aria-describedby={codeInvalid ? holdId : undefined}
      onClickCapture={guard} onChangeCapture={guard} onBlurCapture={guard}
      onKeyDownCapture={(event) => { if (event.key !== "Tab" && event.key !== "Escape") guard(event); }}>
      <StepSections node={node} issues={own} />
    </fieldset>
    {codeInvalid && <span id={holdId} hidden>{DRAFT_HOLD.edit}</span>}
    {/* a drive's commands stay open to read while the code does not parse; their editors hold their own settings. */}
    {isRunStep(node) && <DriveCommands node={node} issues={own} />}
  </div>;
}

function StepSections({ node, issues }: { node: SetlistNode; issues: readonly AutoError[] }) {
  switch (node.kind) {
    case "composer": return <DriveSections node={node} issues={issues} />;
    case "to": return <ToSections node={node} issues={issues} />;
    case "command": return <CommandSections node={node} />;
    case "wait": return <WaitSections node={node} />;
    case "setlist": return <NestedSections node={node} />;
    case "group": return <GroupSections node={node} />;
    case "check": return <CheckSections node={node} />;
  }
}

/** a step that drives a path. */
type PathStep = Extract<SetlistNode, { kind: "composer" }>;

/** a drive's path, how it can end early, its own commands and what it relates to. */
function DriveSections({ node, issues }: { node: PathStep; issues: readonly AutoError[] }) {
  const paths = useProjectStore((s) => s.paths);
  const store = useAutoEditorStore.getState();
  const path = paths[node.composerId];
  const options = [
    ...(path ? [] : [{ value: node.composerId, label: node.composerId ? "Missing path" : "Pick a path", disabled: true }]),
    ...Object.values(paths).map((p) => ({ value: p.id, label: p.name })),
    { value: NEW_PATH, label: "Create new path" },
  ];
  // a new path is made, picked for this step, and opened on Paths.
  const choosePath = (value: string) => {
    if (value !== NEW_PATH) { store.updateTyped(node.id, { kind: "composer", composerId: value }); return; }
    const created = useProjectStore.getState().newPath("New path");
    store.updateTyped(node.id, { kind: "composer", composerId: created.id });
    openPathFromAuto(created.id);
  };
  return <>
    <PanelSection title="Drive" sectionId="auto.drive" testid="step-path">
      <PanelRow label="Path">
        <Select aria-label="Path" className="auto-panel__select" value={node.composerId} options={options} onChange={choosePath}
          renderOption={(option) => option.value === NEW_PATH ? <span className="step-path__create">{option.label}</span> : option.label} />
      </PanelRow>
      <div className="auto-panel__actions-row">
        <Button size="sm" data-tutorial="edit-path-here" disabled={!path} onClick={() => useAutoEditorStore.getState().startPathEditing(node.id)}>Edit path here</Button>
        <Button size="sm" disabled={!path} title={path ? "Open on Paths, where a change reaches every auto that drives it" : undefined}
          onClick={() => path && openPathFromAuto(path.id)}>Open path</Button>
      </div>
    </PanelSection>
    <DriveEnding step={node} issues={issues} />
  </>;
}

/** the heading a drive-to step arrives at: none, or a set angle. */
type TargetHeading = "any" | "fixed";

/** the Position source choices that are not a saved waypoint, as the path's waypoint inspector has them. */
const CUSTOM_POSE = "__custom";
const NEW_POSE = "__new";
const MISSING_POSE = "__missing";

/**
 * a drive to one target: where it is, the saved waypoint it follows if any,
 * the heading the robot arrives at, the bias that shapes the curve there, and
 * how the drive can end early. The field moves and turns the target and its
 * bias by their handles. A target linked to a saved waypoint has the
 * waypoint's position and heading, and an edit of either here or on the
 * field changes the waypoint. A target only robot code has shows its code,
 * with a way to place it here.
 */

function ToSections({ node, issues }: { node: ToNode; issues: readonly AutoError[] }) {
  const measure = useMeasurements();
  const name = useNames();
  const units = useSettingsStore((s) => s.units);
  const store = useAutoEditorStore.getState();
  const set = (patch: Partial<ToNode>) => store.updateTyped(node.id, { kind: "to", ...patch });
  const bias = validBias(node.bias);
  const biasLabel = name("shape.bias");
  const poses = usePoseStore((s) => s.poses);
  const saved = node.poseId ? poses[node.poseId] : undefined;
  const pose = saved?.kind === "waypoint" ? saved : undefined;
  const source = node.poseId == null ? CUSTOM_POSE : pose ? pose.id : MISSING_POSE;
  // a new bias points the way the preview's leg arrives, from where the step before leaves the robot.
  const addBias = () => {
    const leg = useAutoEditorStore.getState().toPaths.get(toPathId(node.id));
    const [start, target] = leg?.waypoints ?? [];
    const arriving = start && target && Math.hypot(target.x - start.x, target.y - start.y) > 1e-6
      ? headingInAlliance(Math.atan2(target.y - start.y, target.x - start.x), leg!.origin ?? "blue", "blue", leg!) : node.headingRad ?? 0;
    set({ bias: { dirRad: arriving, reachM: 0.5 } });
  };
  if (node.code) {
    // a target read from code was never placed: its position starts where a new step's does.
    return <>
      <PanelSection title="Target" sectionId="auto.target" testid="step-target">
        <PanelRow label="Code"><span className="auto-panel__text auto-panel__mono" data-testid="step-code-only">{node.code.text}</span></PanelRow>
        <div className="auto-panel__actions-row">
          <Button size="sm" title="Replaces the code with a position the field can move" onClick={() => set({ code: undefined, ...(node.x === 0 && node.y === 0 ? newTarget() : {}) })}>Set a position</Button>
        </div>
      </PanelSection>
      <DriveEnding step={node} issues={issues} />
    </>;
  }
  const mode: TargetHeading = node.headingRad == null ? "any" : "fixed";
  // a linked target's position and heading are its saved waypoint's: an edit here moves the waypoint, and every path and step on it.
  const move = (patch: { x?: number; y?: number; headingRad?: number }) => {
    if (pose) usePoseStore.getState().updatePose(pose.id, patch);
    else set(patch);
  };
  const link = (to: WaypointPose) => set({ x: to.x, y: to.y, headingRad: to.headingRad, poseId: to.id });
  const saveAsPose = () => link(usePoseStore.getState().newPose(nextPoseName(poses), { x: node.x, y: node.y, headingRad: node.headingRad ?? 0 }));
  return <>
    <PanelSection title="Target" sectionId="auto.target" testid="step-target">
      <PanelRow label="Position" row="position">
        <span className="waypoint-panel__pair">
          <UnitLengthField label="X" inlineLabel compact valueM={node.x} unit={units} ariaLabel="target x" style={{ margin: 0, minWidth: 0 }}
            onChangeM={(x) => move({ x })} />
          <UnitLengthField label="Y" inlineLabel compact valueM={node.y} unit={units} ariaLabel="target y" style={{ margin: 0, minWidth: 0 }}
            onChangeM={(y) => move({ y })} />
        </span>
      </PanelRow>
      <PanelRow label="Position source">
        <Select aria-label="target position source" title="Custom position unlinks the saved waypoint and keeps its coordinates."
          value={source} style={{ width: 150 }}
          options={[
            { value: CUSTOM_POSE, label: "Custom position" },
            ...(source === MISSING_POSE ? [{ value: MISSING_POSE, label: "Missing waypoint", disabled: true }] : []),
            ...sortedPoses(poses).map((entry) => ({ value: entry.id, label: entry.name, disabled: entry.kind === "landmark" })),
            { value: NEW_POSE, label: "Save waypoint…" },
          ]}
          renderValue={(option) => option.label}
          renderOption={(option) => poses[option.value]?.kind === "landmark"
            ? <span className="limit-option"><span>{option.label}</span><small>{LANDMARK_DESTINATION_ISSUE}</small></span>
            : option.label}
          onChange={(value) => {
            const picked = poses[value];
            if (value === CUSTOM_POSE) set({ poseId: undefined });
            else if (value === NEW_POSE) saveAsPose();
            else if (picked?.kind === "waypoint") link(picked);
          }} />
      </PanelRow>
      {pose && <>
        <PanelRow label="Name">
          <WaypointNameField key={pose.id} pose={pose} ariaLabel="target waypoint name" />
        </PanelRow>
        <PanelNote>Moving or renaming this saved waypoint changes every path and auto that uses it.</PanelNote>
      </>}
      {!pose && <PanelRow label="Heading" row="heading">
        <SegmentedControl size="sm" ariaLabel="target heading" value={mode}
          options={[
            { value: "any", label: name("heading.any"), hint: `${name("heading.any")}: the robot arrives facing whichever way it is, with no heading required.` },
            { value: "fixed", label: "Angle", hint: "Arrives facing a set angle." },
          ]}
          onChange={(value) => set({ headingRad: value === "any" ? undefined : node.headingRad ?? 0 })} />
      </PanelRow>}
      {mode === "fixed" && <PanelRow label={`Rotation (${measure.unit("rad")})`} row="rotation">
        <NumberField value={node.headingRad ?? 0} step={1} detent={45} si="rad" ariaLabel="target heading angle" width={120}
          onChange={(headingRad) => move({ headingRad })} onUnset={pose ? undefined : () => set({ headingRad: undefined })} />
      </PanelRow>}
      {bias ? <PanelRow label={biasLabel} row="bias">
        <span className="waypoint-panel__inline waypoint-panel__bias" data-testid="target-bias">
          <NumberField ariaLabel={`${biasLabel} angle`} value={bias.dirRad} si="rad" step={1} detent={45} width={64}
            onChange={(dirRad) => set({ bias: { ...bias, dirRad } })} />
          <NumberField ariaLabel={`${biasLabel} reach`} value={bias.reachM} si="m" width={64}
            onChange={(reachM) => set({ bias: { ...bias, reachM: Math.max(MIN_BIAS_REACH_M, reachM) } })} />
          <RemoveButton label={`Remove ${biasLabel.toLowerCase()}`} onClick={() => set({ bias: undefined })} />
        </span>
      </PanelRow> : <PanelRow label={biasLabel} row="bias">
        <span className="waypoint-panel__inline">
          <span className="waypoint-panel__value" data-testid="target-bias">Automatic</span>
          <IconButton size="sm" aria-label={`Set ${biasLabel.toLowerCase()}`} title={`Set a ${biasLabel.toLowerCase()} here`} onClick={addBias}>
            <Icon name="plus" size={14} /></IconButton>
        </span>
      </PanelRow>}
    </PanelSection>
    <DriveEnding step={node} issues={issues} />
  </>;
}

/**
 * a drive's own commands, then what the drive relates to. The commands
 * section opens for a command opened from elsewhere, such as its mark on the
 * field, so its editor can take focus.
 */
function DriveCommands({ node, issues }: { node: RunStep; issues: readonly AutoError[] }) {
  const path = useProjectStore((s) => node.kind === "composer" ? s.paths[node.composerId] : undefined);
  const count = useStepCommandCount(node);
  const holds = useAutoEditorStore((s) => s.selectedRunCommandId != null && (node.commands ?? []).some((entry) => entry.id === s.selectedRunCommandId));
  return <>
    <PanelSection title="Waypoint commands" count={count || undefined} sectionId="auto.commands" defaultOpen={false} testid="step-commands-section"
      open={holds ? true : undefined} onToggle={(open) => { if (!open && holds) useAutoEditorStore.getState().selectRunCommand(null); }}>
      <StepRunCommands step={node} issues={issues} bare />
    </PanelSection>
    {node.kind === "to" ? <ToDetails node={node} /> : <DriveDetails node={node} path={path} />}
  </>;
}

/** when a drive to a target starts, and where the preview starts its leg. */
function ToDetails({ node }: { node: ToNode }) {
  const measure = useMeasurements();
  const schedule = useAutoSchedule()?.schedule;
  const drawn = useAutoEditorStore((s) => s.toPaths.has(toPathId(node.id)));
  const bar = schedule?.bars.find((candidate) => candidate.nodeId === node.id);
  return <PanelSection title="Details" sectionId="auto.details" defaultOpen={false} testid="step-details">
    {bar && <PanelRow label="Starts at"><span className="auto-panel__text auto-panel__mono">{`${measure.value(bar.startS, "s", 1, true)} s`}</span></PanelRow>}
    <PanelNote>{drawn ? "Drives from where the step before leaves the robot. The robot plans the drive from its own pose as the step starts."
      : "Drives from wherever the step before leaves the robot."}</PanelNote>
  </PanelSection>;
}

/** when the drive starts, how far it reaches past the bumpers, the alliance it is drawn for, other autos and its connecting drive. */
function DriveDetails({ node, path }: { node: PathStep; path?: PathProject }) {
  const measure = useMeasurements();
  const auto = useAutoEditorStore((s) => s.auto);
  const autos = useProjectStore((s) => s.autos);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const presets = useRobotStore((s) => s.config.extensions);
  const connection = useAutoEditorStore((s) => s.connections.find((c) => c.nodeId === node.id));
  const schedule = useAutoSchedule()?.schedule;
  const alliance = useAutoAlliance();
  const lookup = useMemo(() => buildNamedCommandLookup(bindingCommands), [bindingCommands]);
  const effects = useMemo(() => buildEffectMap(bindingCommands, presets ?? []), [bindingCommands, presets]);
  const extension = useMemo(() => path ? extensionWords(runExtensions(path, node.commands ?? [], lookup, effects), presets ?? []) : null,
    [path, node, lookup, effects, presets]);
  const others = useMemo(() => path && auto ? autosDriving(path.id, autos, auto.id) : [], [path, auto, autos]);
  const bar = schedule?.bars.find((candidate) => candidate.nodeId === node.id);
  const drawnFor = path?.origin ?? "blue";
  const name = (side: string) => side === "red" ? "Red" : side === "blue" ? "Blue" : "Neutral";
  return <PanelSection title="Details" sectionId="auto.details" defaultOpen={false} testid="step-details">
    {bar && <PanelRow label="Starts at"><span className="auto-panel__text auto-panel__mono">{`${measure.value(bar.startS, "s", 1, true)} s`}</span></PanelRow>}
    <PanelRow label="Extension"><span className="auto-panel__text">{extension ?? "None"}</span></PanelRow>
    {path && oppositeAlliance(drawnFor, alliance) && <PanelRow label="Drawn for">
      <span className="auto-panel__text" data-testid="step-alliance-note">{`${name(drawnFor)}, flipped for ${name(alliance)}`}</span></PanelRow>}
    {others.length > 0 && <PanelRow label="Also in"><span className="auto-panel__text">{others.map((other) => other.name).join(", ")}</span></PanelRow>}
    {connection && <PanelNote>{`${connection.predicted ? "Predicted. " : ""}${connectionNote(connection, measure.preferences)}`}</PanelNote>}
  </PanelSection>;
}

/** a code-only step's code and the button that adds its command to Library. */
function CodeOnlyRows({ code }: { code: NonNullable<Extract<SetlistNode, { kind: "command" }>["code"]> }) {
  const [error, setError] = useState<string | null>(null);
  const what = codeOnlyWhat(code);
  return <>
    <PanelRow label="Code"><span className="auto-panel__text auto-panel__mono" data-testid="step-code-only">{code.text}</span></PanelRow>
    <Button size="sm" title={`Library gets a ${code.text.replace(/\(\)$/, "")} command that points at this ${what}`}
      onClick={() => { setError(null); try { addCodeToLibrary(code); } catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); } }}>
      {`Add ${code.text.replace(/\(\)$/, "")} to Library`}</Button>
    {error && <p className="isec__error" role="alert">{error}</p>}
  </>;
}

/** a Run command step: its command and the estimate the preview times it by, then what the command does. */
function CommandSections({ node }: { node: Extract<SetlistNode, { kind: "command" }> }) {
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const language = useSettingsStore((s) => s.defaultLang);
  const commands = useMemo(() => Object.values(buildNamedCommandLookup(bindingCommands).byId), [bindingCommands]);
  const store = useAutoEditorStore.getState();
  const commandId = stepCommandId(node, commands);
  const command = commands.find((c) => c.id === commandId);
  const codeOnly = codeOnlyOf(node, commands);
  const options = [
    // a code-only step runs code Library has no command for; picking a command replaces it.
    { value: "", label: codeOnly ? `${codeOnly.text} · code only` : "Pick a command", disabled: true },
    ...(command || !commandId ? [] : [{ value: commandId, label: "Missing command", disabled: true }]),
    ...commands.map((c) => ({ value: c.id, label: c.label })),
    ...(commands.length === 0 ? [NO_COMMANDS_OPTION] : []),
  ];
  const code = command ? command.codeRefs[language] : "";
  const fallback = node.estDurationS === undefined ? bindingCommands.find((c) => c.id === commandId)?.previewEstimateS : undefined;
  return <>
    <PanelSection title="Command" sectionId="auto.command" testid="step-command">
      <PanelRow label="Command">
        <Select aria-label="Command" className="auto-panel__select" value={commandId} options={options}
          onChange={(v) => {
            // a step without its own estimate takes the command's Preview estimate.
            const estimate = node.estDurationS === undefined ? bindingCommands.find((c) => c.id === v)?.previewEstimateS : undefined;
            store.updateTyped(node.id, { kind: "command", commandId: v, ...(node.code ? { code: undefined } : {}), ...(estimate === undefined ? {} : { estDurationS: estimate }) });
          }} />
      </PanelRow>
      {codeOnly && <CodeOnlyRows code={codeOnly} />}
      <PanelRow label={<span title={fallback === undefined ? "Only the preview uses this. On the robot the command runs until it finishes."
        : "Only the preview uses this. Until it is set, the command's Preview estimate is used. On the robot the command runs until it finishes."}>Preview estimate (s)</span>}>
        <NumberField value={node.estDurationS ?? fallback ?? 0} step={0.1} si="s" width={120} ariaLabel="estimated duration"
          onChange={(n) => store.updateTyped(node.id, { kind: "command", estDurationS: Math.max(0, n) })} />
      </PanelRow>
    </PanelSection>
    <PanelSection title="Details" sectionId="auto.details" defaultOpen={false} testid="context-command">
      {command ? <>
        <PanelRow label="Drivetrain"><span className="auto-panel__text">{DRIVE_WORDS[command.driveOwnership]}</span></PanelRow>
        <PanelRow label="Footprint"><span className="auto-panel__text">{EFFECT_WORDS[command.effect.kind]}</span></PanelRow>
        <PanelRow label="Code"><span className="auto-panel__text auto-panel__mono">{code || "No code name"}</span></PanelRow>
      </> : <PanelNote>{codeOnly ? "Shown as code only until Library has this command." : node.commandId ? "The command is missing from the Library." : "No command picked."}</PanelNote>}
      <Button size="sm" onClick={() => openScreen({ view: "commands", ...(command ? { id: command.id } : {}) })}>Open in Library</Button>
    </PanelSection>
  </>;
}

function WaitSections({ node }: { node: Extract<SetlistNode, { kind: "wait" }> }) {
  const store = useAutoEditorStore.getState();
  const measure = useMeasurements();
  const bar = useAutoSchedule()?.schedule.bars.find((candidate) => candidate.nodeId === node.id);
  return <PanelSection title="Wait" sectionId="auto.wait" testid="step-wait">
    <PanelRow label="Wait for (s)">
      <NumberField value={node.seconds} step={0.1} si="s" width={120} ariaLabel="wait seconds"
        onChange={(n) => store.updateTyped(node.id, { kind: "wait", seconds: Math.max(0, n) })} />
    </PanelRow>
    {bar && <PanelRow label="Starts at"><span className="auto-panel__text auto-panel__mono">{`${measure.value(bar.startS, "s", 1, true)} s`}</span></PanelRow>}
  </PanelSection>;
}

/** a Run auto step: the auto it runs, its length and a way to it. */
function NestedSections({ node }: { node: Extract<SetlistNode, { kind: "setlist" }> }) {
  const measure = useMeasurements();
  // the auto's first route may need a drive to its start first.
  const connection = useAutoEditorStore((s) => s.connections.find((c) => c.nodeId === node.id));
  const autos = useProjectStore((s) => s.autos);
  const hostId = useAutoEditorStore((s) => s.auto?.id ?? "");
  const store = useAutoEditorStore.getState();
  const look = { autoRoot: (id: string) => autos[id] ? toLegacyAutoNode(autos[id].root) : undefined };
  const nested = autos[node.setlistId];
  const options = [
    ...(nested ? [] : [{ value: node.setlistId, label: node.setlistId ? "Missing auto" : "Pick an auto", disabled: true }]),
    ...Object.values(autos).filter((a) => a.id !== hostId).map((a) => ({
      value: a.id, label: a.name, disabled: referenceCycle(hostId, a.id, look),
    })),
  ];
  return <PanelSection title="Auto" sectionId="auto.nested" testid="step-auto">
    <PanelNote>Runs that auto's steps in place. An auto cannot contain itself.</PanelNote>
    <PanelRow label="Auto">
      <Select aria-label="Nested auto" className="auto-panel__select" value={node.setlistId} options={options}
        onChange={(v) => store.updateTyped(node.id, { kind: "setlist", setlistId: v })} />
    </PanelRow>
    {nested && <Button size="sm" onClick={() => openScreen({ view: "auto", id: nested.id })}>Open auto</Button>}
    {connection && <PanelNote>{`${connection.predicted ? "Predicted. " : ""}${connectionNote(connection, measure.preferences)}`}</PanelNote>}
  </PanelSection>;
}

/** a group's type and a deadline's leader. */
function GroupSections({ node }: { node: GroupNode }) {
  const store = useAutoEditorStore.getState();
  // a Check side of several steps is a sequence group; another type would not be a side the bindings run.
  const side = useAutoEditorStore((s) => s.auto != null && findParent(s.auto.root as SetlistNode, node.id)?.kind === "check");
  const groupLabel = useGroupLabel();
  const stepName = useStepName();
  const types: SetlistGroupType[] = ["sequence", "parallel", "race", "deadline"];
  const leader = node.children[0];
  return <PanelSection title="Group" sectionId="auto.group" testid="step-group">
    {side ? <PanelRow label="Type"><span className="auto-panel__text">{groupLabel("sequence")}</span></PanelRow> : <PanelRow label="Type">
      <SegmentedControl ariaLabel="Type" size="sm" value={node.type} options={types.map((type) => ({ value: type, label: groupLabel(type) }))}
        onChange={(type) => store.setGroupType(node.id, type as SetlistGroupType)} />
    </PanelRow>}
    <PanelNote>{side ? "A side's steps run one after another." : GROUP_DESC[node.type]}</PanelNote>
    {node.type === "deadline" && <PanelRow label="Leader">
      <Select aria-label="Leader" className="auto-panel__select" value={leader?.id ?? ""} disabled={node.children.length < 2}
        options={node.children.map((c) => ({ value: c.id, label: stepName(c) }))}
        onChange={(id) => store.setLeader(node.id, id)} />
    </PanelRow>}
  </PanelSection>;
}

/** a Check's condition, its two sides, and what it reads. */
function CheckSections({ node }: { node: CheckNode }) {
  const name = useNames();
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const language = useSettingsStore((s) => s.defaultLang);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const stepName = useStepName();
  const store = useAutoEditorStore.getState();
  const condition = node.condition;
  const set = (next: CheckCondition) => store.updateTyped(node.id, { kind: "check", condition: next });
  const known = condition.kind === "matchTime" || condition.kind === "sensor";
  const value = !known ? "unknown" : condition.kind === "matchTime" ? "matchTime" : `sensor:${condition.sensorId}`;
  const sensor = condition.kind === "sensor" ? sensors.find((candidate) => candidate.id === condition.sensorId) : undefined;
  const missing = condition.kind === "sensor" && condition.sensorId !== "" && !sensor;
  const options = [
    ...(!known ? [{ value, label: "Unknown condition", disabled: true }] : []),
    ...(condition.kind === "sensor" && !condition.sensorId ? [{ value: "sensor:", label: "Pick a sensor", disabled: true }] : []),
    ...(missing ? [{ value, label: "Missing sensor", disabled: true }] : []),
    ...sensors.map((candidate) => ({ value: `sensor:${candidate.id}`, label: candidate.label.trim() || "Unnamed sensor" })),
    { value: "matchTime", label: "Match time" },
  ];
  const code = sensor ? sensor.codeRefs[language] : "";
  const sideNames = (lane: CheckLane) => sideSteps(node[lane]).map(stepName).join(", ");
  return <>
    <PanelSection title={name("check.step")} sectionId="auto.check" testid="step-check">
      <PanelRow label={<span title={`Checks once, when the auto reaches this step. A sensor passes when it reads true; a match time passes once the auto has run that long. ${name("check.yes")} runs when the check passes, and ${name("check.no")} when it does not.`}>{name("check.test")}</span>}>
        <Select aria-label={name("check.test")} data-check="condition" className="auto-panel__select" value={value} options={options}
          onChange={(next) => set(next === "matchTime" ? { kind: "matchTime", seconds: MATCH_TIME_DEFAULT } : { kind: "sensor", sensorId: next.slice("sensor:".length) })} />
      </PanelRow>
      {condition.kind === "matchTime" && <PanelRow label="At least (s)">
        <NumberField value={condition.seconds} step={0.5} si="s" width={120} ariaLabel="match time seconds"
          onChange={(seconds) => set({ kind: "matchTime", seconds: Math.max(0, seconds) })} />
      </PanelRow>}
    </PanelSection>
    <PanelSection title="Sides" sectionId="auto.sides" testid="step-sides">
      {(["yes", "no"] as const).map((lane) => {
        const side = name(lane === "yes" ? "check.yes" : "check.no");
        const kept = node.keptSides?.[lane];
        if (node[lane] != null) return <PanelRow key={lane} label={side}><span className="auto-panel__text" data-testid={`side-${lane}`}>{sideNames(lane)}</span></PanelRow>;
        return <PanelRow key={lane} label={side} stack>
          <div className="step-side" data-testid={`lane-${node.id}-${lane}`}>
            {kept ? <span className="step-side__kept">
              <span>A step of a kind this version doesn't know</span>
              <IconButton size="sm" variant="ghost" aria-label={`Remove the ${side} side's step`} title="Remove step" disabled={codeInvalid}
                onClick={() => store.setCheckLane(node.id, lane, null)}><Icon name="close" size={14} /></IconButton>
            </span> : <LaneKinds checkId={node.id} lane={lane} side={side} disabled={codeInvalid} />}
          </div>
        </PanelRow>;
      })}
      <PanelNote>An empty side can start with Drive, Run command or Run auto.</PanelNote>
    </PanelSection>
    <PanelSection title="Details" sectionId="auto.details" defaultOpen={false} testid="context-check">
      <PanelRow label="Passes when"><span className="auto-panel__text auto-panel__mono">
        {condition.kind === "matchTime" ? `match time ≥ ${condition.seconds} s` : code ? `${code} is true` : "it reads true"}</span></PanelRow>
      <PanelRow label="Code"><span className="auto-panel__text auto-panel__mono">{condition.kind === "matchTime" ? "—" : code || "No code name"}</span></PanelRow>
      {condition.kind !== "matchTime" && <Button size="sm" onClick={() => openScreen({ view: "sensors", ...(sensor ? { id: sensor.id } : {}) })}>Open in Library</Button>}
    </PanelSection>
  </>;
}

/** the kinds a Check's empty side can start with; picking one fills the side and selects it. */
function LaneKinds({ checkId, lane, side, disabled }: { checkId: string; lane: CheckLane; side: string; disabled?: boolean }) {
  const fill = (step: SetlistNode) => {
    const store = useAutoEditorStore.getState();
    if (store.setCheckLane(checkId, lane, step as never)) store.openNewStep(step.id);
  };
  return <span className="scheck__kinds" role="group" aria-label={`Add a step for ${side}`}>
    <Button size="sm" disabled={disabled} aria-label={`${side}: drive a path`} onClick={() => fill({ kind: "composer", id: nodeId(), composerId: "" })}>Drive</Button>
    <Button size="sm" disabled={disabled} aria-label={`${side}: drive to a target`} onClick={() => fill({ kind: "to", id: nodeId(), ...newTarget() })}>Drive to</Button>
    <Button size="sm" disabled={disabled} aria-label={`${side}: run a command`} onClick={() => fill({ kind: "command", id: nodeId(), commandId: "" })}>Run command</Button>
    <Button size="sm" disabled={disabled} aria-label={`${side}: run an auto`} onClick={() => fill({ kind: "setlist", id: nodeId(), setlistId: "" })}>Run auto</Button>
  </span>;
}

/**
 * the drive's path edited in place: a way back to the step, how the path's
 * start joins the drive before it, the selected waypoint and its settings,
 * and the step's own commands there. With no waypoint selected it lists the
 * path's waypoints.
 */
function EditingPanel({ step, issues, onFinish, shown }: { step: PathStep; issues: readonly AutoError[]; onFinish: () => void; shown: boolean }) {
  // a request for the step's settings lands on the way back to them while its path is edited.
  const focusStepId = useAutoEditorStore((s) => s.focusStepId);
  const back = useRef<HTMLButtonElement>(null);
  useLayoutEffect(() => {
    if (!shown || focusStepId == null) return;
    if (focusStepId === step.id) back.current?.focus();
    useAutoEditorStore.getState().clearFocusStep();
  }, [focusStepId, step.id, shown]);
  const path = useProjectStore((s) => s.paths[step.composerId]);
  const loaded = useEditorStore((s) => s.pathId === step.composerId);
  const selected = useEditorStore((s) => s.pathId === step.composerId && s.selected != null && s.waypoints[s.selected] ? s.selected : null);
  const waypoint = useEditorStore((s) => selected != null ? s.waypoints[selected] : null);
  const poseName = usePoseStore((s) => waypoint?.poseId ? s.poses[waypoint.poseId]?.name : undefined);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const units = useSettingsStore((s) => s.units);
  const words = useAutoWaypoints(step);
  const joins = useJoinName(step);
  const name = path?.name ?? "Path";
  return <AutoWaypointContext.Provider value={words}>
    <Head kind="Editing path · in this auto" name={name} />
    <PanelSection title="Path" sectionId="auto.editing" testid="editing-path">
      <Button ref={back} size="sm" className="auto-panel__back" iconLeft={<Icon name="chevron-left" size={12} />} onClick={onFinish}
        data-testid="waypoint-crumb">{`Back to the ${name} step`}</Button>
      <PanelRow label="Start"><span className="auto-panel__text">{joins ? `joins ${joins}` : "starts the auto"}</span></PanelRow>
      {waypoint && selected != null && <PanelRow label={`${selected === 0 ? "Start" : waypointLabel(selected)}${poseName ? ` · ${poseName}` : ""}`}>
        <span className="auto-panel__text auto-panel__mono">{fmtXY(waypoint.x, waypoint.y, units)}</span></PanelRow>}
      <PanelNote>{`Edits change the path itself, so other autos that use ${name} change too.`}</PanelNote>
    </PanelSection>
    {loaded && selected == null && <PanelSection title="Waypoints" sectionId="auto.waypoints" testid="context-waypoints">
      <fieldset className="auto-panel__settings" aria-label="Path editing" disabled={codeInvalid} title={codeInvalid ? DRAFT_HOLD.edit : undefined}>
        <div className="path-outline auto-panel__waypoints" {...{ [DOCUMENT_ATTRIBUTE]: "path" }}><WaypointList /></div>
      </fieldset>
    </PanelSection>}
    {loaded && selected != null && <div data-testid="auto-waypoint-inspector">
      {/* an auto draft that does not parse holds the path too: the auto's code would be emitted again over it. */}
      <fieldset className="auto-panel__settings" aria-label="Waypoint settings" disabled={codeInvalid} title={codeInvalid ? DRAFT_HOLD.edit : undefined}>
        <div {...{ [DOCUMENT_ATTRIBUTE]: "path" }}><WaypointInspector index={selected} /></div>
      </fieldset>
      {selected > 0 && <PanelSection title="Commands in this auto" sectionId="auto.waypoint-commands" testid="waypoint-step-commands">
        <StepRunCommands step={step} issues={issues.filter((issue) => issue.nodeId === step.id)} waypoint={selected} bare />
      </PanelSection>}
    </div>}
  </AutoWaypointContext.Provider>;
}

/** the path of the drive that runs before `step`, which its start joins. */
function useJoinName(step: RunStep): string | null {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const paths = useProjectStore((s) => s.paths);
  return useMemo(() => {
    if (!root) return null;
    let previous: string | null = null, found: string | null = null;
    const visit = (node: SetlistNode): boolean => {
      if (node.id === step.id) { found = previous; return true; }
      if (node.kind === "composer") previous = paths[node.composerId]?.name ?? previous;
      if (node.kind === "to") previous = "the drive before";
      return (node.kind === "group" || node.kind === "check") && (node.kind === "group" ? node.children : [...sideSteps(node.yes), ...sideSteps(node.no)]).some(visit);
    };
    visit(root);
    return found;
  }, [root, paths, step.id]);
}

