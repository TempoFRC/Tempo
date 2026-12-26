import { isLockMarker } from "./rotationLocks";
import { useMeasurements } from "../../units/useMeasurements";
// a waypoint is a place plus how the robot gets there. The panel shows what
// needs attention, then "Position" for the waypoint itself, "From <previous>"
// for the drive that ends at it, and the drive's rotation markers, commands
// and conditions in sections that start closed.
import { useMemo, useReducer, useRef } from "react";
import { useEditorStore, currentEditorPlanStamp, followPose, type Bias, type EventMarker, type Heading, type RotTarget, type Waypoint } from "./pathEditorStore";
import { biasHandleEnds, biasUse, biasWarningFor, handleBias, isBiasShortenedWarning, MIN_BIAS_REACH_M, startBiasIssue, validBias } from "./bias";
import { usePoseStore, sortedPoses, nextPoseName, LANDMARK_DESTINATION_ISSUE } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { PanelNote, PanelRow, PanelSection } from "../../components/panel/RightPanel";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { NumberField } from "../../components/form/NumberField";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Select } from "../../components/form/Select";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { RemoveButton } from "../../components/RemoveButton";
import { OptionalNumberField } from "./OptionalNumberField";
import { CommandPicker } from "./CommandPicker";
import { isFixedHeading, START_HEADING_ISSUE, type PathIssue } from "./pathIssues";
import { junctions } from "./legControl";
import { useNames } from "../../vocabulary/names";
import { pathEndingSummary } from "./PathEndingNote";
import { COMMAND_TIMINGS, SegmentTolerance } from "./SegmentCommands";
import { waypointWarning } from "./planWarnings";
import { waypointLabel } from "./pathFormat";
import { standardControlIssue } from "./standardControl";
import { authoredLegLimits, configuredRobotLimits, effectiveAngularLimits, pathLegLimits, presetLimits, resolvedPathLimits, withinRobotLimits, type MotionLimits } from "./pathLimits";
import { acceptLimit, accelerationLimitIssue } from "./pathLimitIssues";
import { isHolonomic, useRobotStore } from "../robot/robotStore";
import { WaypointNameField } from "../poses/WaypointNameField";
import { useAutoWaypoints } from "./AutoWaypointContext";
import { SPEED_LEVELS } from "./speedLevels";
import { useBindingsStore } from "../bindings/bindingsStore";
import { EndConditionPicker, type EndConditionChange } from "./EndConditionPicker";
import { addRotTargetForSegment } from "./RotationTargets";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { resolvedPackShapes } from "../packs/resolveShapes";
import { defaultRegion } from "./RegionSourceSelect";
import { matchingExtension } from "../bindings/extensionResolve";
import "./pathProperties.css";
import "./waypointPanel.css";
import { useSteadyWaypoint, useSteadyWaypoints } from "./useSteadyWaypoints";

const CUSTOM_POSE = "__custom";
const NEW_POSE = "__new";
const MISSING_POSE = "__missing";
/** the slowest pass-through the panel writes; Tempo reads 0% as a stop. */
const MIN_THROUGH = 0.01;

export function headingMode(h: Heading): "any" | "fixed" | "face" {
  return h === "any" ? "any" : "facePoint" in h ? "face" : "fixed";
}

const NO_ISSUES: readonly PathIssue[] = [];

/** `issues` are the waypoint's own blocking issues; one whose field is a position also shows on that field. */
export function WaypointInspector({ index, issues = NO_ISSUES }: { index: number; issues?: readonly PathIssue[] }) {
  const w = useSteadyWaypoint(index);
  if (!w) return null;
  const positionIssue = issues.find((issue) => issue.path === `waypoints.${index}`);
  return (
    <div className="path-properties path-properties--waypoint waypoint-panel" key={w.id}>
      <AttentionSection index={index} issues={issues} position={positionIssue} />
      <PositionSection index={index} w={w} issue={positionIssue} />
      {index > 0 && <DriveSections index={index} w={w} />}
    </div>
  );
}

/**
 * the waypoint's blocking issues and the core's bias warnings, each a line in
 * the danger color. The `position` issue reads in full under X and Y, so its
 * line here names the field and says what is wrong in a few words.
 */
function AttentionSection({ index, issues, position }: { index: number; issues: readonly PathIssue[]; position?: PathIssue }) {
  const measure = useMeasurements();
  const biasWarning = useBiasWarning(index);
  const waypoints = useEditorStore((s) => s.waypoints);
  const differential = useRobotStore((s) => s.config.drivetrainType === "differential");
  const startIssue = index === 0 ? startBiasIssue(waypoints, differential) : null;
  const notes: { key: string; text: string; testid?: string }[] = [
    ...issues.map((issue) => ({ key: issue.id, text: issue === position && issue.brief ? `Position: ${issue.brief}` : measure.text(issue.message) })),
    ...(biasWarning ? [{ key: "bias", text: biasWarning, testid: "bias-warning" }] : []),
    ...(startIssue ? [{ key: "start-bias", text: startIssue.replace(/^\[Tempo\] leg 1: a/, "A"), testid: "start-bias-issue" }] : []),
  ];
  if (notes.length === 0) return null;
  return <PanelSection title="Needs attention" count={notes.length} sectionId="attention" testid="wp-attention">
    {notes.map((note) => <p key={note.key} className="isec__error" role="alert" data-testid={note.testid}>{note.text}</p>)}
  </PanelSection>;
}

/** the drive that ends here, its rotation markers, its commands and its rarely changed settings. */
function DriveSections({ index, w }: { index: number; w: Waypoint }) {
  const limits = useLegLimits(index, w);
  // inside an auto the step lists its own commands and the path's markers are edited on the Paths screen.
  const inAuto = useAutoWaypoints() != null;
  const differential = useRobotStore((s) => s.config.drivetrainType === "differential");
  return <>
    <LegSection index={index} w={w} limits={limits} />
    {!inAuto && !differential && <RotationSection index={index} />}
    {!inAuto && <CommandsSection index={index} w={w} />}
    <ConditionsSection index={index} w={w} />
  </>;
}

/** the waypoint itself: where it is, the saved waypoint it follows, which way the robot faces there, its bias and the terrain crossed on the way here. */
function PositionSection({ index, w, issue }: { index: number; w: Waypoint; issue?: PathIssue }) {
  const measure = useMeasurements();
  const moveWaypoint = useEditorStore((s) => s.moveWaypoint);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const poses = usePoseStore((s) => s.poses);
  const units = useSettingsStore((s) => s.units);
  const fixed = isFixedHeading(w.heading);
  const list = sortedPoses(poses);
  const known = w.poseId == null || poses[w.poseId] != null;
  const value = w.poseId == null ? CUSTOM_POSE : known ? w.poseId : MISSING_POSE;
  const errorId = `wp-${index}-position-error`;

  const usePose = (id: string) => {
    const pose = poses[id];
    if (!pose || pose.kind === "landmark") return;
    updateWaypoint(index, followPose({ ...w, poseId: id }, pose));
  };
  const saveAsPose = () => {
    const headingRad = isFixedHeading(w.heading) ? w.heading.fixedRad : 0;
    const pose = usePoseStore.getState().newPose(nextPoseName(poses), { x: w.x, y: w.y, headingRad });
    updateWaypoint(index, { poseId: pose.id });
  };

  return (
    <PanelSection title="Position" sectionId="position" testid="wp-position">
      <PanelRow label="Position" row="position">
        <span className="waypoint-panel__pair">
          <UnitLengthField label="X" inlineLabel compact valueM={w.x} unit={units} ariaLabel="waypoint x" style={{ margin: 0, minWidth: 0 }}
            invalid={issue != null} describedBy={issue ? errorId : undefined} onChangeM={(m) => moveWaypoint(index, m, w.y)} />
          <UnitLengthField label="Y" inlineLabel compact valueM={w.y} unit={units} ariaLabel="waypoint y" style={{ margin: 0, minWidth: 0 }}
            invalid={issue != null} describedBy={issue ? errorId : undefined} onChangeM={(m) => moveWaypoint(index, w.x, m)} />
        </span>
      </PanelRow>
      {issue && <p className="isec__error" role="alert" id={errorId}>{measure.text(issue.message)}</p>}
      <PanelRow label="Position source">
        <Select aria-label="position source" title="Custom position unlinks the saved waypoint and keeps its coordinates."
          value={value} style={{ width: 150 }}
          options={[
            { value: CUSTOM_POSE, label: "Custom position" },
            ...(known ? [] : [{ value: MISSING_POSE, label: "Missing waypoint", disabled: true }]),
            ...list.map((p) => ({ value: p.id, label: p.name, disabled: p.kind === "landmark" })),
            { value: NEW_POSE, label: "Save waypoint…" },
          ]}
          renderValue={(option) => option.label}
          renderOption={(option) => poses[option.value]?.kind === "landmark"
            ? <span className="limit-option"><span>{option.label}</span><small>{LANDMARK_DESTINATION_ISSUE}</small></span>
            : option.label}
          onChange={(v) => {
            if (v === CUSTOM_POSE) updateWaypoint(index, { poseId: null });
            else if (v === NEW_POSE) saveAsPose();
            else if (v !== MISSING_POSE) usePose(v);
          }} />
      </PanelRow>
      {w.poseId && known && <>
        <PanelRow label="Name">
          <WaypointNameField key={w.poseId} pose={poses[w.poseId]} ariaLabel="waypoint name" />
        </PanelRow>
        <PanelNote>Renames this saved waypoint in every path that uses it.</PanelNote>
      </>}
      <HeadingRows index={index} w={w} />
      {index === 0 && !fixed && <>
        <PanelRow label="">
          <Button size="sm" onClick={() => updateWaypoint(index, { heading: { fixedRad: 0 } })}>Use zero rotation</Button>
        </PanelRow>
        <PanelNote warning role="alert">{START_HEADING_ISSUE}</PanelNote>
      </>}
      <BiasRows index={index} />
      {index > 0 && <CrossingRow index={index} w={w} />}
    </PanelSection>
  );
}

/** Heading: Any, Angle or Point, then the angle or the point. The start always has an angle. */
function HeadingRows({ index, w }: { index: number; w: Waypoint }) {
  const measure = useMeasurements();
  const name = useNames();
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const units = useSettingsStore((s) => s.units);
  const mode = headingMode(w.heading);
  const rotation = isFixedHeading(w.heading) ? w.heading.fixedRad : 0;
  const set = (heading: Heading) => updateWaypoint(index, { heading });
  const face = mode === "face" ? (w.heading as { facePoint: { x: number; y: number } }).facePoint : { x: w.x + 1, y: w.y };
  const facePoint = () => ({ facePoint: { x: Math.round((w.x + 1) * 100) / 100, y: Math.round(w.y * 100) / 100 } });
  return <>
    {index > 0 && <PanelRow label="Heading" row="heading">
      <SegmentedControl size="sm" ariaLabel="heading mode" value={mode}
        options={[
          { value: "any", label: name("heading.any"), hint: `${name("heading.any")}: the planner picks the heading that drives here fastest.` },
          { value: "fixed", label: "Angle", hint: "Arrives facing a set angle." },
          { value: "face", label: "Point", hint: `${name("heading.face")}: faces a field point while driving here.` },
        ]}
        onChange={(value) => set(value === "any" ? "any" : value === "fixed" ? { fixedRad: rotation } : facePoint())} />
    </PanelRow>}
    {(index === 0 || mode === "fixed") && <PanelRow label={`Rotation (${measure.unit("rad")})`} row="rotation">
      <NumberField value={rotation} step={1} detent={45} si="rad" ariaLabel="heading angle" width={120}
        onChange={(n) => set({ fixedRad: n })} onUnset={index > 0 ? () => set("any") : undefined} />
    </PanelRow>}
    {mode === "face" && <PanelRow label={name("heading.face")} row="face-point">
      <span className="waypoint-panel__pair" role="group" aria-label={`${name("heading.facing")} point`}>
        <UnitLengthField label="X" inlineLabel compact valueM={face.x} unit={units} ariaLabel="face x" style={{ margin: 0, minWidth: 0 }}
          onChangeM={(m) => set({ facePoint: { x: m, y: face.y } })} />
        <UnitLengthField label="Y" inlineLabel compact valueM={face.y} unit={units} ariaLabel="face y" style={{ margin: 0, minWidth: 0 }}
          onChangeM={(m) => set({ facePoint: { x: face.x, y: m } })} />
      </span>
    </PanelRow>}
  </>;
}

/** the plan the field shows, when it is for the path as it stands. */
function useCurrentPlan() {
  return useEditorStore((s) => s.planStamp === currentEditorPlanStamp() ? s.plan : null);
}

/**
 * the core's warning that this waypoint's bias would collide, so its leg is
 * planned without it, in the waypoint's own words; null otherwise. A bias the
 * core only shortened still shapes the leg and gets a note under Bias instead.
 */
function useBiasWarning(index: number): string | null {
  const current = useCurrentPlan();
  const bias = validBias(useEditorStore((s) => s.waypoints[index]?.bias));
  if (!bias || !current) return null;
  const mine = (current.warnings ?? []).filter((message) => biasWarningFor(message, index));
  const use = biasUse(current, index, bias.reachM);
  const warning = current.biasReaches && use?.usedM !== 0 ? undefined : mine.find((message) => !isBiasShortenedWarning(message));
  return warning ? waypointWarning(warning) : null;
}

/**
 * the bias the field's handles set: its direction and reach, removable, or
 * Automatic with a button that sets the bias the curve already has there.
 * A note follows when the core shortened it to clear an obstacle: the plan's
 * own reach for it is shorter than the stored one, or, from a plan that
 * reports no reaches, the core's shortened-bias warning names it.
 */
function BiasRows({ index }: { index: number }) {
  const vocab = useNames();
  const current = useCurrentPlan();
  const count = useEditorStore((s) => s.waypoints.length);
  const differential = useRobotStore((s) => s.config.drivetrainType === "differential");
  const bias = validBias(useEditorStore((s) => s.waypoints[index]?.bias));
  const use = bias && current ? biasUse(current, index, bias.reachM) : undefined;
  const mine = bias && current ? (current.warnings ?? []).filter((message) => biasWarningFor(message, index)) : [];
  const shortened = bias && current && (current.biasReaches ? use != null && use.usedM > 0 : mine.some(isBiasShortenedWarning));
  if (biasHandleEnds(count, index) == null) return null;
  const label = vocab("shape.bias");
  const set = (next: Bias | undefined) => useEditorStore.getState().updateWaypoint(index, { bias: next });
  if (!bias) return <PanelRow label={label} row="bias">
    <span className="waypoint-panel__inline">
      <span className="waypoint-panel__value" data-testid="wp-bias">Automatic</span>
      <IconButton size="sm" aria-label={`Set ${label.toLowerCase()}`} title={`Set a ${label.toLowerCase()} here`} onClick={() => {
        const shown = handleBias(useEditorStore.getState().waypoints, index, { plan: current, differential });
        if (shown) set(shown.bias);
      }}><Icon name="plus" size={14} /></IconButton>
    </span>
  </PanelRow>;
  return <>
    <PanelRow label={label} row="bias">
      <span className="waypoint-panel__inline waypoint-panel__bias" data-testid="wp-bias">
        <NumberField ariaLabel={`${label} angle`} value={bias.dirRad} si="rad" step={1} detent={45} width={64}
          onChange={(dirRad) => set({ ...bias, dirRad })} />
        <NumberField ariaLabel={`${label} reach`} value={bias.reachM} si="m" width={64}
          onChange={(reachM) => set({ ...bias, reachM: Math.max(MIN_BIAS_REACH_M, reachM) })} />
        <RemoveButton label={`Remove ${label.toLowerCase()}`} onClick={() => set(undefined)} />
      </span>
    </PanelRow>
    {shortened && <p role="status" data-testid="bias-shortened" className="right-panel__note right-panel__note--warning">
      {use?.reason ? `Shortened to clear an obstacle: ${use.reason}.` : "Shortened to clear an obstacle."}</p>}
  </>;
}

/** the selected or inherited limits' problem, shown in the drive's section. */
function useLimitsIssue(index: number): string | undefined {
  const maxV = useEditorStore((s) => s.maxV);
  const maxA = useEditorStore((s) => s.maxA);
  const maxC = useEditorStore((s) => s.maxC);
  const maxOmega = useEditorStore((s) => s.maxOmega);
  const maxAlpha = useEditorStore((s) => s.maxAlpha);
  const robotLimits = useEditorStore((s) => s.robotLimits);
  const waypoints = useSteadyWaypoints();
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const robot = configuredRobotLimits(useRobotStore((s) => s.config));
  const path = { maxV, maxA, maxC, maxOmega, maxAlpha, robotLimits, waypoints, constraintZones };
  return accelerationLimitIssue(pathLegLimits(path, robot)[index].maxA, !!authoredLegLimits(path, robot)[index].preset);
}

type LimitKey = "maxVel" | "maxAccel" | "maxCentripetal" | "maxAngVel" | "maxAngAccel";

interface LegLimits {
  /** the Speed menu's choice: `defaults`, `custom`, `previous` or a preset. */
  source: string;
  options: { value: string; label: string; limits: MotionLimits | null; disabled?: boolean }[];
  /** the limits the choice selects, before speed zones. */
  selected: MotionLimits;
  /** the limits the drive here runs with: speed zones included, within the robot's Speed.FULL. */
  effective: MotionLimits;
  defaults: MotionLimits;
  /** a speed zone or the robot's Speed.FULL lowers this drive below its selected limits. */
  limited: boolean;
  /** the robot's Speed.FULL is what lowers it. */
  robotLowered: boolean;
  /** the drivetrain turns independently of its travel, so angular limits apply. */
  holonomic: boolean;
  choose: (value: string) => void;
  /** one custom limit; null leaves it blank, which takes Default limits. */
  setLimit: (key: LimitKey, value: number | null) => void;
}

/** the Speed choice of the drive to waypoint `index` and what it resolves to, shared by the rows that edit it. */
function useLegLimits(index: number, w: Waypoint): LegLimits {
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const maxV = useEditorStore((s) => s.maxV);
  const maxA = useEditorStore((s) => s.maxA);
  const maxC = useEditorStore((s) => s.maxC);
  const maxOmega = useEditorStore((s) => s.maxOmega);
  const maxAlpha = useEditorStore((s) => s.maxAlpha);
  const robotLimits = useEditorStore((s) => s.robotLimits);
  const waypoints = useSteadyWaypoints();
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const config = useRobotStore((s) => s.config);
  const robot = configuredRobotLimits();
  const path = { maxV, maxA, maxC, maxOmega, maxAlpha, robotLimits, waypoints, constraintZones };
  const authored = authoredLegLimits(path, robot);
  const selected = authored[index];
  const zoned = pathLegLimits(path, robot)[index];
  const effective = withinRobotLimits(zoned, robot);
  const presets = SPEED_LEVELS.map((preset) => ({
    value: preset, label: preset[0] + preset.slice(1).toLowerCase(), limits: presetLimits(preset, robot),
    disabled: accelerationLimitIssue(presetLimits(preset, robot).maxA) !== undefined,
  }));
  const selectedAngular = effectiveAngularLimits(selected);
  const effectiveAngular = effectiveAngularLimits(effective);
  const robotLowered = effective.maxV < zoned.maxV || effective.maxA < zoned.maxA || effective.maxC < zoned.maxC;
  const limited = robotLowered || effective.maxV < selected.maxV || effective.maxA < selected.maxA
    || effectiveAngular.maxOmega < selectedAngular.maxOmega || effectiveAngular.maxAlpha < selectedAngular.maxAlpha;
  const update = (patch: Partial<Waypoint>) => updateWaypoint(index, patch);
  const clear = { preset: null, maxVel: null, maxAccel: null, maxCentripetal: null, maxAngVel: null, maxAngAccel: null };
  // waypoint states written or picked here as Custom. A Custom waypoint with
  // every limit blank stores what Default limits stores, so the data alone
  // cannot tell them apart; undo back to one of these states reads Custom
  // again, and any other change to the waypoint (a code edit, another source)
  // reads from the data.
  const customLegs = useRef(new WeakSet<Waypoint>());
  const [, rerender] = useReducer((n: number) => n + 1, 0);
  const holdCustom = () => { customLegs.current.add(useEditorStore.getState().waypoints[index]); rerender(); };
  const defaults = resolvedPathLimits(path);
  const distinctPrevious = index > 1 && (["maxV", "maxA", "maxC", "maxOmega", "maxAlpha"] as const)
    .some((key) => Math.abs((authored[index - 1][key] ?? 0) - (defaults[key] ?? 0)) > 1e-9);
  const stored = w.inheritLimits ? distinctPrevious ? "previous" : "defaults"
    : w.preset ?? (w.maxVel != null || w.maxAccel != null || w.maxCentripetal != null || w.maxAngVel != null || w.maxAngAccel != null ? "custom" : "defaults");
  const source = stored === "defaults" && customLegs.current.has(w) ? "custom" : stored;
  const options: LegLimits["options"] = [
    { value: "defaults", label: "Default limits", limits: defaults },
    ...(distinctPrevious
      ? [{ value: "previous", label: `Same as ${waypointLabel(index - 1)}`, limits: authored[index - 1] }] : []),
    ...presets,
    { value: "custom", label: "Custom", limits: source === "custom" ? selected : null },
  ];
  const setLimit = (key: LimitKey, value: number | null) => {
    update({ inheritLimits: false, preset: null, [key]: value });
    holdCustom();
  };
  const choose = (value: string) => {
    const state = useEditorStore.getState();
    // a waypoint already on Default limits, inheriting or not, stores nothing
    // for Custom or Default limits and adds no undo step.
    if ((value === "custom" || value === "defaults") && stored === "defaults") {
      if (value === "custom") customLegs.current.add(w); else customLegs.current.delete(w);
      rerender();
      return;
    }
    state.beginGesture();
    // Custom starts from the limits the preset or the waypoint before gave, so the fields open on them.
    if (value === "custom") update({ ...clear, inheritLimits: false, ...(stored !== "custom" ? limitFields(selected) : {}) });
    else update({ ...clear, inheritLimits: value === "previous",
      ...(value !== "previous" && value !== "defaults" ? { preset: value as Waypoint["preset"] } : {}) });
    state.endGesture();
    if (value === "custom") holdCustom();
  };
  return { source, options, selected, effective, defaults, limited, robotLowered, holonomic: isHolonomic(config.drivetrainType), choose, setLimit };
}

/** `limits` as a waypoint's custom limits; an angular limit the limits leave open stays blank. */
export function limitFields(limits: MotionLimits): Pick<Waypoint, LimitKey> {
  const angular = (value: number | undefined) => value != null && Number.isFinite(value) && value > 0 ? value : null;
  return { maxVel: limits.maxV, maxAccel: limits.maxA, maxCentripetal: limits.maxC,
    maxAngVel: angular(limits.maxOmega), maxAngAccel: angular(limits.maxAlpha) };
}

/** the drive that ends here: its speed, how it arrives, how close it must get, the shape of its curve and the robot's extension. */
function LegSection({ index, w, limits }: { index: number; w: Waypoint; limits: LegLimits }) {
  const limitsIssue = useLimitsIssue(index);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const control = standardControlIssue(w);
  return (
    <PanelSection title={`From ${waypointLabel(index - 1)}`} sectionId="leg" testid="wp-getting-here">
      <SpeedRows limits={limits} w={w} />
      {limitsIssue && <p className="isec__error" role="alert">{limitsIssue}</p>}
      <ArrivalRows index={index} w={w} />
      <SegmentTolerance index={index} />
      <PanelRow label="Curve" carries row="curve">
        <SegmentedControl size="sm" ariaLabel="curve" value={w.curve ?? "smooth"}
          options={[{ value: "smooth", label: "Smooth" }, { value: "straight", label: "Straight" }]}
          onChange={(v) => updateWaypoint(index, { curve: v as Waypoint["curve"] })} />
      </PanelRow>
      <ExtensionRows index={index} w={w} />
      {control != null && <>
        <p className="isec__error" role="alert">{control}</p>
        <Button size="sm" onClick={() => updateWaypoint(index, { follow: undefined, followArg: undefined })}>Use standard control</Button>
      </>}
    </PanelSection>
  );
}

/** the Speed choice, the custom limits it opens, and the lower limits a speed zone or the robot imposes. */
function SpeedRows({ w, limits }: { w: Waypoint; limits: LegLimits }) {
  const measure = useMeasurements();
  const { source, options, defaults, limited, robotLowered, effective, choose, setLimit } = limits;
  const angularUnit = useSettingsStore((s) => s.angularUnit);
  const custom = source === "custom";
  // a blank angular limit takes the path's default, or the robot's where the path sets none.
  const angular = effectiveAngularLimits(defaults);
  const blank = { maxAngVel: angular.maxOmega, maxAngAccel: angular.maxAlpha };
  return (
    <div className="waypoint-panel__group" data-testid="waypoint-limits">
      <PanelRow label="Speed" carries row="speed">
        <Select aria-label="waypoint limits source" className="limits-select" value={source} options={options} menuMinWidth={340}
          style={{ width: 150 }} renderValue={(option) => option.label}
          renderOption={(option) => {
            const values = options.find((entry) => entry.value === option.value)!.limits;
            return <span className="limit-option"><span>{option.label}</span>
              {option.disabled ? <small>Current cannot overcome drivetrain losses.</small> : values && <LimitValues limits={values} />}</span>;
          }}
          onChange={choose} />
      </PanelRow>
      {custom && <div role="group" aria-label="Custom limits" data-testid="limit-values"
        className={limits.holonomic ? "limit-rows limit-rows--angular" : "limit-rows"}>
        {([["Velocity", "max vel", "maxVel", "maxV", "m/s"], ["Acceleration", "max accel", "maxAccel", "maxA", "m/s²"],
          ["Centripetal", "max centripetal here", "maxCentripetal", "maxC", "m/s²"]] as const).map(([label, aria, key, limit, si]) =>
          <PanelRow key={key} label={label}>
            {/* a blank custom value uses Default limits, which its placeholder shows. */}
            <OptionalNumberField ariaLabel={aria} si={si} width={120} displayPrecision={2}
              placeholder={measure.value(defaults[limit] ?? 0, si, 2)} value={w[key] ?? null}
              onChange={(value) => { if (value === null || acceptLimit(value)) setLimit(key, value); }} />
          </PanelRow>)}
        {limits.holonomic && <div role="group" aria-label="Custom rotation limits">
          {([["Angular velocity", "max angular velocity", "maxAngVel", "rad/s"],
            ["Angular acceleration", "max angular acceleration", "maxAngAccel", "rad/s²"]] as const).map(([label, aria, key, si]) =>
            <PanelRow key={key} label={label}>
              <OptionalNumberField key={angularUnit} ariaLabel={aria} si={si} width={120} displayPrecision={2}
                placeholder={Number.isFinite(blank[key]) && blank[key] > 0 ? measure.value(blank[key], si, 2) : "robot"}
                value={w[key] == null ? null : w[key]} onChange={(value) => {
                  if (value === null || (Number.isFinite(value) && value >= 0)) setLimit(key, value);
                }} />
            </PanelRow>)}
        </div>}
      </div>}
      {limited && <div role="status" data-testid={robotLowered ? "robot-limits" : "zone-limits"}>
        <PanelRow label={robotLowered ? "Robot limits" : "Speed zone"} row={robotLowered ? "robot-limits" : "zone-limits"}><LimitValues limits={effective} /></PanelRow>
      </div>}
    </div>
  );
}

/** a drive's three linear limits, labelled, as each Speed choice lists them. */
export function LimitValues({ limits }: { limits: MotionLimits }) {
  const measure = useMeasurements();
  const value = (n: number, unit: string) => <span>{measure.value(n, unit, 2)} <small>{measure.unit(unit)}</small></span>;
  return <span className="limit-values">
    <span><small>Velocity</small>{value(limits.maxV, "m/s")}</span>
    <span><small>Acceleration</small>{value(limits.maxA, "m/s²")}</span>
    <span><small>Centripetal</small>{value(limits.maxC, "m/s²")}</span>
  </span>;
}

/** how the robot arrives: through, stopped or paused, or at the path's end its finishing speed. */
function ArrivalRows({ index, w }: { index: number; w: Waypoint }) {
  const measure = useMeasurements();
  const name = useNames();
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const isLast = useEditorStore((s) => index === s.waypoints.length - 1);
  const pathEndVel = useEditorStore((s) => s.endVel);
  const pathMaxV = useEditorStore((s) => s.maxV);
  const headingStop = useEditorStore((s) => [index, index + 1].some((leg) => {
    const waypoint = s.waypoints[leg];
    return waypoint?.crossings?.some((crossing) => crossing.target && (
      crossing.target.headingRad !== undefined || waypoint.heading !== "any"
      || s.rotTargets.some((target) => target.segment === leg && !isLockMarker(target))
    ));
  }));
  const update = (patch: Partial<Waypoint>) => updateWaypoint(index, patch);
  const fraction = w.junction?.type === "smooth" ? w.junction.fraction ?? 1 : 1;
  const moving = w.junction == null || w.junction.type === "smooth";
  const finishSpeed = w.endVel ?? pathEndVel;
  const arrival = !isLast ? w.junction?.type ?? "smooth"
    : w.junction?.type === "wait" ? "wait" : finishSpeed > 0 && moving ? "smooth" : "stop";
  const choices = junctions(name, isLast);
  // the end of the path offers Stop and its finishing speed; a pause stored there stays listed.
  const options = isLast
    ? [choices[1], choices[0], ...(arrival === "wait" ? [choices[2]] : [])]
    : [...choices];
  return (
    <div className="waypoint-panel__group" data-testid="waypoint-arrival">
      <PanelRow label={isLast ? "Finish" : "Arrival"} carries={!isLast} row="arrival">
        <SegmentedControl size="sm" ariaLabel="waypoint transition" value={arrival} options={options}
          onChange={(v) => {
            update({ junction: v === "stop" ? { type: "stop" } : v === "wait" ? { type: "wait", seconds: 1 } : null,
              ...(isLast ? { endVel: v === "smooth" ? finishSpeed || Math.min(1, pathMaxV) : 0 } : {}),
            });
          }} />
      </PanelRow>
      {!isLast && moving && <PanelRow label={`${name("arrival.passing")} (%)`}>
        <NumberField value={Math.round(fraction * 100)} step={5} si="%" ariaLabel={name("arrival.passing")} width={120}
          onChange={(n) => { const f = Math.min(1, Math.max(MIN_THROUGH, n / 100)); update({ junction: f >= 1 ? null : { type: "smooth", fraction: f } }); }} />
      </PanelRow>}
      {w.junction?.type === "wait" && <PanelRow label="Pause (s)">
        <NumberField value={w.junction.seconds} step={0.1} si="s" ariaLabel="wait seconds" width={120}
          onChange={(n) => update({ junction: { type: "wait", seconds: Math.max(0, n) } })} />
      </PanelRow>}
      {isLast && arrival === "smooth" && <PanelRow label={`${name("arrival.finish")} (${measure.unit("m/s")})`}>
        <OptionalNumberField ariaLabel="end vel" si="m/s" placeholder="stop" min={0} width={120}
          value={finishSpeed} onChange={(n) => update({ endVel: n ?? 0 })} />
      </PanelRow>}
      {headingStop && <PanelNote role="status">Stops at this waypoint for crossing rotation.</PanelNote>}
    </div>
  );
}

const percent = (fraction: number) => Math.round(fraction * 100);

/** a rotation marker as the Rotation section lists it: what it is, and where on the way here. */
function markerRow(marker: RotTarget, words: { angle: (rad: number) => string; pose: (id: string) => string | undefined; point: (x: number, y: number) => string }): { label: string; value: string } {
  if (marker.kind === "angle") return { label: `Target ${words.angle(marker.rad)}`, value: `${percent(marker.at)}%` };
  if (marker.kind === "aim") {
    const point = (marker.poseId && words.pose(marker.poseId)) || words.point(marker.aimX, marker.aimY);
    return { label: `Aim · ${point}`, value: `${percent(marker.at)}–${percent(marker.until)}%` };
  }
  if (marker.kind === "lock") return { label: "Lock", value: `${percent(marker.at)}%` };
  if (marker.kind === "key") return { label: "Key", value: `${percent(marker.at)}%` };
  return { label: "Marker", value: `${percent((marker as { at: number }).at)}%` };
}

/** the rotation markers on the way here; picking one edits it in the panel. */
function RotationSection({ index }: { index: number }) {
  const measure = useMeasurements();
  const all = useEditorStore((s) => s.rotTargets);
  const poses = usePoseStore((s) => s.poses);
  const markers = useMemo(() => all.filter((marker) => marker.segment === index).sort((a, b) => a.at - b.at), [all, index]);
  const words = {
    angle: (rad: number) => measure.format(rad, "rad"),
    pose: (id: string) => poses[id]?.name,
    point: (x: number, y: number) => `${measure.value(x, "m", 2)}, ${measure.value(y, "m", 2)} ${measure.unit("m")}`,
  };
  return (
    <PanelSection title="Rotation" count={markers.length || undefined} sectionId="rotation" defaultOpen={false} testid="wp-rotation"
      add={{ label: "Rotation", ariaLabel: "Add rotation target", title: "Add a rotation target on the way here",
        onClick: () => {
          addRotTargetForSegment(index);
          const state = useEditorStore.getState();
          if (state.selectedRot) state.selectItem({ kind: "rot", id: state.selectedRot });
        } }}>
      {markers.length === 0 && <PanelRow label="None" />}
      {markers.map((marker) => {
        const row = markerRow(marker, words);
        return <div key={marker.id} className="waypoint-panel__entry">
          <button type="button" className="waypoint-panel__item" data-testid={`wp-rotation-${marker.id}`}
            onClick={() => useEditorStore.getState().selectItem({ kind: "rot", id: marker.id })}>
            <span>{row.label}</span><span className="waypoint-panel__value">{row.value}</span>
          </button>
          <RemoveButton label={`Remove ${row.label}`} onClick={() => useEditorStore.getState().deleteRotTarget(marker.id)} />
        </div>;
      })}
    </PanelSection>
  );
}

/**
 * the path's commands at this waypoint, in one list. Each row picks its
 * command and when it runs: before the robot leaves the waypoint before, while
 * it drives here, at a point on the way, or once it arrives.
 */
function CommandsSection({ index, w }: { index: number; w: Waypoint }) {
  const events = w.events ?? [];
  const store = useEditorStore.getState();
  return (
    <PanelSection title="Commands" count={events.length || undefined} sectionId="commands" defaultOpen={false} testid="wp-commands"
      add={{ label: "Command", ariaLabel: "Add command", title: "Add a command at this waypoint", onClick: () => store.addEvent(index) }}>
      {events.length === 0 && <PanelRow label="None" />}
      {events.map((event, n) => <div key={event.id} className="waypoint-command" role="group" aria-label={`Command ${n + 1}`}
        data-testid={`wp-command-${event.id}`}>
        <div className="waypoint-command__line">
          <CommandPicker ariaLabel={`command ${n + 1}`} value={event.name}
            onChange={(name) => store.updateEvent(index, event.id, { name })} />
          <RemoveButton label={`Remove command ${n + 1}`} onClick={() => store.deleteEvent(index, event.id)} />
        </div>
        <div className="waypoint-command__line">
          <Select aria-label={`command ${n + 1} timing`} value={event.phase} options={COMMAND_TIMINGS} style={{ flex: "1 1 auto", minWidth: 0 }}
            onChange={(phase) => store.updateEvent(index, event.id, { phase: phase as EventMarker["phase"] })} />
          {event.phase === "at" && <OptionalNumberField ariaLabel={`command ${n + 1} position`} si="%" min={0} max={100} width={72}
            value={Math.round((event.fraction ?? 0.5) * 100)}
            onChange={(value) => { if (value != null) store.updateEvent(index, event.id, { fraction: Math.min(1, Math.max(0, value / 100)) }); }} />}
        </div>
      </div>)}
    </PanelSection>
  );
}

/** the drive's conditions: how it ends early, who finishes it and the area it stays in. */
function ConditionsSection({ index, w }: { index: number; w: Waypoint }) {
  const name = useNames();
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const simple = useSettingsStore((s) => s.simpleNames);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const update = (patch: Partial<Waypoint>) => updateWaypoint(index, patch);
  const ending = pathEndingSummary(w, (id) => sensors.find((sensor) => sensor.id === id)?.label, simple);
  const changeUntil = ({ untilSensor, until }: EndConditionChange) => {
    if (untilSensor) update({ untilSensor, until: null });
    else update({ untilSensor: null, ...(until !== undefined ? { until } : {}) });
  };
  const clear = () => {
    const state = useEditorStore.getState();
    state.beginGesture();
    update({ until: null, untilSensor: null, timeout: null, failCase: null });
    state.endGesture();
  };
  const fallback = w.failCase?.command ?? "";
  return (
    <PanelSection title={ending ? "Conditions · ends early" : "Conditions"} sectionId="more" defaultOpen={false} testid="wp-more">
      <div data-row="end-until"><PanelRow label={name("end.until")} stack={!!(w.until && !w.untilSensor)}>
        <EndConditionPicker key={w.id} sensorId={w.untilSensor} typed={w.until} ariaLabel={name("end.until")}
          inputLabel={`${name("end.until")} code name`} onChange={changeUntil} />
      </PanelRow></div>
      <div data-row="end-limit"><PanelRow label={`${name("end.limit")} (s)`}>
        <OptionalNumberField ariaLabel={name("end.limit")} si="s" placeholder="None" min={0.01} width={120}
          value={w.timeout ?? w.failCase?.timeoutSec ?? null}
          onChange={(seconds) => update({ timeout: seconds, ...(w.failCase ? { failCase: { ...w.failCase, timeoutSec: null } } : {}) })} />
      </PanelRow></div>
      <div data-row="end-fallback"><PanelRow label={name("end.fallback")}>
        <CommandPicker ariaLabel={name("end.fallback")} none="None" value={fallback} style={{ width: 150 }}
          onChange={(command) => update({ failCase: command ? { timeoutSec: w.failCase?.timeoutSec ?? null, command } : null })} />
      </PanelRow></div>
      <PanelRow label="Arrive with">
        <CommandPicker ariaLabel="arrive with command" none="None" value={w.arriveWith?.command ?? ""} style={{ width: 150 }}
          onChange={(command) => update({ arriveWith: command ? { ...w.arriveWith, command } : null })} />
      </PanelRow>
      {w.arriveWith && <PanelRow label="Arrive with from (%)">
        <OptionalNumberField ariaLabel="arrive with from" si="%" placeholder="at waypoint" min={0} max={100} width={120}
          value={w.arriveWith.fraction == null ? null : Math.round(w.arriveWith.fraction * 1000) / 10}
          onChange={(n) => update({ arriveWith: n == null ? { command: w.arriveWith!.command } : { command: w.arriveWith!.command, fraction: Math.min(1, Math.max(0, n / 100)) } })} />
      </PanelRow>}
      <KeepInRow index={index} w={w} />
      {ending && <PanelRow label="" row="path-ending">
        <Button size="sm" onClick={clear} title={ending}>Clear ending</Button>
      </PanelRow>}
    </PanelSection>
  );
}

/** the game pack's area ids, and its terrain ids, from the active pack. */
function usePackIds(): { areas: string[]; terrains: string[] } {
  const pack = usePackStore(selectActivePack);
  return useMemo(() => {
    const shapes = pack ? resolvedPackShapes(pack) : [];
    const ids = (bucket: string) => [...new Set(shapes.filter((shape) => shape.bucket === bucket).map((shape) => shape.id))];
    return { areas: ids("region"), terrains: ids("terrain") };
  }, [pack]);
}

/** the keep-in: none, a game-pack area, or a custom shape, which the keep-in's own panel edits. */
function KeepInRow({ index, w }: { index: number; w: Waypoint }) {
  const vocab = useNames();
  const { areas } = usePackIds();
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const keepIn = w.keepIn;
  const value = keepIn == null ? "" : keepIn.kind === "zone" || keepIn.kind === "near" ? `zone:${keepIn.id}` : "custom";
  const missing = (keepIn?.kind === "zone" || keepIn?.kind === "near") && !areas.includes(keepIn.id);
  return <PanelRow label={vocab("zone.keepIn")}>
    <span className="waypoint-panel__inline">
      <Select aria-label={vocab("zone.keepIn").toLowerCase()} value={value} style={{ width: 150 }}
        options={[
          { value: "", label: "None" },
          ...(missing ? [{ value, label: `${keepIn.id} (missing)`, disabled: true }] : []),
          ...areas.map((id) => ({ value: `zone:${id}`, label: id })),
          { value: "custom", label: "Custom area" },
        ]}
        onChange={(next) => {
          if (next === "") updateWaypoint(index, { keepIn: null });
          else if (next.startsWith("zone:")) updateWaypoint(index, { keepIn: { kind: "zone", id: next.slice(5) } });
          else if (value !== "custom") {
            const region = defaultRegion("rect", true);
            if (region.kind === "rect") updateWaypoint(index, { keepIn: region });
          }
          if (next === "custom" && w.id) useEditorStore.getState().selectItem({ kind: "keepIn", waypointId: w.id });
        }} />
      {value === "custom" && w.id && <IconButton size="sm" aria-label={`Edit ${vocab("zone.keepIn").toLowerCase()} area`} title={`Edit ${vocab("zone.keepIn").toLowerCase()} area`}
        onClick={() => useEditorStore.getState().selectItem({ kind: "keepIn", waypointId: w.id! })}><Icon name="chevron-right" size={14} /></IconButton>}
    </span>
  </PanelRow>;
}

/** Crossing: none, or the terrain of the way here's first crossing; further crossings and targets open in the crossing's panel. */
function CrossingRow({ index, w }: { index: number; w: Waypoint }) {
  const { terrains } = usePackIds();
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const crossings = w.crossings ?? [];
  const first = crossings[0];
  const value = first ? first.terrainId : "";
  const ids = first && !terrains.includes(first.terrainId) ? [first.terrainId, ...terrains] : terrains;
  return <PanelRow label="Crossing">
    <span className="waypoint-panel__inline">
      <Select aria-label="crossing" value={value} style={{ width: 150 }}
        options={[{ value: "", label: "None" }, ...ids.map((id) => ({ value: id, label: id || "Unnamed terrain" }))]}
        onChange={(terrainId) => {
          if (!terrainId) updateWaypoint(index, { crossings: crossings.slice(1) });
          else if (first) updateWaypoint(index, { crossings: [{ ...first, terrainId }, ...crossings.slice(1)] });
          else updateWaypoint(index, { crossings: [{ terrainId, allowanceM: 0 }] });
        }} />
      {first && w.id && <IconButton size="sm" aria-label={crossings.length > 1 ? `Edit ${crossings.length} crossings` : "Edit crossing"}
        title={crossings.length > 1 ? `${crossings.length} crossings` : "Edit crossing"}
        onClick={() => useEditorStore.getState().selectItem({ kind: "crossing", waypointId: w.id!, index: 0 })}><Icon name="chevron-right" size={14} /></IconButton>}
    </span>
  </PanelRow>;
}

/** Extension: from commands, none, custom dimensions or one of the robot's named extensions, carried to later legs in code. */
function ExtensionRows({ index, w }: { index: number; w: Waypoint }) {
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const named = useRobotStore((s) => s.config.extensions ?? []);
  const mode = w.extensionMode ?? (w.extension ? "custom" : "auto");
  const selectedNamed = matchingExtension(w.extension, named);
  const value = mode === "custom" ? selectedNamed ? `named:${selectedNamed.id}` : "custom" : mode;
  const set = (extensionMode: NonNullable<Waypoint["extensionMode"]>, extension: Waypoint["extension"]) => {
    const state = useEditorStore.getState();
    state.beginGesture();
    updateWaypoint(index, { extensionMode, extension });
    state.endGesture();
  };
  const measure = useMeasurements();
  return <>
    <PanelRow label="Extension" carries row="extension">
      <Select aria-label="robot extension mode" value={value} style={{ width: 150 }}
        options={[
          { value: "auto", label: "From commands" },
          ...named.map((item) => ({ value: `named:${item.id}`, label: item.name })),
          { value: "custom", label: "Custom dimensions" },
          { value: "none", label: "No extension" },
        ]}
        onChange={(next) => {
          if (next === "auto" || next === "none") { set(next, null); return; }
          if (next === "custom") { set("custom", w.extension ?? { frontM: 0, backM: 0, leftM: 0, rightM: 0 }); return; }
          const preset = named.find((item) => item.id === next.replace(/^named:/, ""));
          if (preset) set("custom", { ...preset.extension });
        }} />
    </PanelRow>
    {value === "custom" && ([["frontM", "Front"], ["backM", "Back"], ["leftM", "Left"], ["rightM", "Right"]] as const).map(([side, label]) =>
      <PanelRow key={side} label={`${label} (${measure.unit("m")})`}>
        <NumberField ariaLabel={`${label} extension`} value={w.extension?.[side] ?? 0} si="m" width={120}
          onChange={(distance) => set("custom", { frontM: 0, backM: 0, leftM: 0, rightM: 0, ...w.extension, [side]: Math.max(0, distance) })} />
      </PanelRow>)}
  </>;
}
