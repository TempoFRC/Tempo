// the path's own settings, shown while nothing is selected: its waypoints,
// the path as a whole (alliance, odometry, the speed and curve of every leg),
// its default limits, and every item on it.
import { useMemo, type CSSProperties } from "react";
import { useMeasurements } from "../../units/useMeasurements";
import { PanelRow, PanelSection } from "../../components/panel/RightPanel";
import { NumberField } from "../../components/form/NumberField";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Select } from "../../components/form/Select";
import { Button } from "../../components/Button";
import { useProjectStore } from "../../workspace/projectStore";
import { useTheme } from "../colors/colorStore";
import { allianceOptions } from "../autos/labels";
import { useRobotStore } from "../robot/robotStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useNames } from "../../vocabulary/names";
import { useEditorStore, selectPathItem, type Waypoint } from "./pathEditorStore";
import { WaypointList, addWaypointAfterSelection } from "./WaypointList";
import { acceptLimit } from "./pathLimitIssues";
import { configuredRobotLimits, withinRobotLimits } from "./pathLimits";
import { SHOWN_TOLERANCE } from "../robot/runtimeLimits";
import { LimitValues } from "./WaypointInspector";
import { deletePathItem, pathItemRows, type ItemTone } from "./pathItems";
import { RemoveButton } from "../../components/RemoveButton";
import { SPEED_LEVELS, type SpeedLevel } from "./speedLevels";
import type { PathIssue } from "./pathIssues";
import { useSteadyWaypoints } from "./useSteadyWaypoints";
import "./pathProperties.css";

export function PathProperties({ issues }: { issues: readonly PathIssue[]; onShowCode: () => void }) {
  return <div className="path-properties path-properties--document">
    <WaypointsSection issues={issues} />
    <PathSection />
    <DefaultLimitsSection />
    <ItemsSection />
  </div>;
}

const presetLabel = (preset: SpeedLevel) => preset[0] + preset.slice(1).toLowerCase();

/** the speed every leg shares: a preset, the default limits, or "mixed" when the legs differ. */
export function sharedLegSpeed(waypoints: readonly Waypoint[]): SpeedLevel | "defaults" | "mixed" {
  const legs = waypoints.slice(1);
  if (legs.length === 0) return "defaults";
  const custom = (w: Waypoint) => w.maxVel != null || w.maxAccel != null || w.maxCentripetal != null || w.maxAngVel != null || w.maxAngAccel != null;
  if (legs.some(custom)) return "mixed";
  const first = legs[0].preset ?? null;
  if (legs.some((w) => (w.preset ?? null) !== first)) return "mixed";
  return first ?? "defaults";
}

/** the curve every leg shares, or "mixed". */
export function sharedLegCurve(waypoints: readonly Waypoint[]): "smooth" | "straight" | "mixed" {
  const legs = waypoints.slice(1);
  if (legs.length === 0) return "smooth";
  const first = legs[0].curve ?? "smooth";
  return legs.every((w) => (w.curve ?? "smooth") === first) ? first : "mixed";
}

/** writes `patch` to every leg as one undo step. */
function setEveryLeg(patch: Partial<Waypoint>): void {
  const state = useEditorStore.getState();
  state.beginGesture();
  state.waypoints.forEach((_, index) => { if (index > 0) useEditorStore.getState().updateWaypoint(index, patch); });
  state.endGesture();
}

function PathSection() {
  const theme = useTheme();
  const alliances = useMemo(() => allianceOptions(theme), [theme]);
  const pathId = useEditorStore((s) => s.pathId);
  const origin = useProjectStore((s) => (pathId ? s.paths[pathId]?.origin : undefined)) ?? "blue";
  const resetOdometry = useEditorStore((s) => s.resetOdometry);
  const waypoints = useSteadyWaypoints();
  const speed = sharedLegSpeed(waypoints);
  const curve = sharedLegCurve(waypoints);
  const noLegs = waypoints.length < 2;
  return <PanelSection title="Path" sectionId="path" testid="path-settings">
    <PanelRow label="Alliance">
      <SegmentedControl size="sm" ariaLabel="Alliance" value={origin} options={alliances}
        onChange={(v) => useEditorStore.getState().setPathOrigin(v as "blue" | "red" | "neutral")} />
    </PanelRow>
    <PanelRow label={<label htmlFor="path-reset-odometry" title="Sets the robot's pose to the start waypoint when this path begins.">Reset odometry</label>}>
      <input id="path-reset-odometry" type="checkbox" className="path-settings__check" aria-label="path reset odometry"
        checked={resetOdometry} onChange={(event) => useEditorStore.getState().setPathResetOdometry(event.target.checked)} />
    </PanelRow>
    <PanelRow label="Speed">
      <Select aria-label="path speed" value={speed} disabled={noLegs} title="Sets the speed of every leg."
        options={[
          { value: "defaults", label: "Default limits" },
          ...SPEED_LEVELS.map((preset) => ({ value: preset, label: presetLabel(preset) })),
          { value: "mixed", label: "Custom", disabled: true },
        ]}
        onChange={(value) => {
          if (value === "mixed") return;
          setEveryLeg({ preset: value === "defaults" ? null : value as SpeedLevel, inheritLimits: false,
            maxVel: null, maxAccel: null, maxCentripetal: null, maxAngVel: null, maxAngAccel: null });
        }} />
    </PanelRow>
    <PanelRow label="Curve">
      <SegmentedControl size="sm" ariaLabel="path curve" value={curve === "mixed" ? "" : curve}
        options={[{ value: "smooth", label: "Smooth", disabled: noLegs }, { value: "straight", label: "Straight", disabled: noLegs }]}
        onChange={(value) => setEveryLeg({ curve: value as Waypoint["curve"] })} />
    </PanelRow>
  </PanelSection>;
}

function DefaultLimitsSection() {
  const maxV = useEditorStore((s) => s.maxV);
  const maxA = useEditorStore((s) => s.maxA);
  const maxC = useEditorStore((s) => s.maxC);
  const robotLimits = useEditorStore((s) => s.robotLimits);
  const robot = useRobotStore((s) => s.config);
  const set = (patch: { maxV?: number; maxA?: number; maxC?: number }) => useEditorStore.getState().setConstraints(patch);
  // the box shows each limit's unit after it, so the label carries none.
  const row = (label: string, aria: string, si: string, value: number, key: "maxV" | "maxA" | "maxC") => <PanelRow label={label}>
    <NumberField si={si} value={value} displayPrecision={2} step={0.1} ariaLabel={aria} width={120}
      onChange={(n) => { if (acceptLimit(n)) set({ [key]: n }); }} />
  </PanelRow>;
  // limits above the robot's Speed.FULL run at it: a path's own, and the entered defaults a path
  // on the robot's defaults holds
  const limits = { maxV, maxA, maxC };
  const planned = withinRobotLimits(limits, configuredRobotLimits(robot));
  const lowered = (["maxV", "maxA", "maxC"] as const).some((key) => planned[key] < limits[key] * (1 - SHOWN_TOLERANCE));
  return <PanelSection title="Default limits" sectionId="limits" defaultOpen={false} testid="planner-limits">
    <div className="limit-rows">
      {row("Velocity", "max velocity", "m/s", maxV, "maxV")}
      {row("Acceleration", "max acceleration", "m/s²", maxA, "maxA")}
      {row("Centripetal", "max centripetal", "m/s²", maxC, "maxC")}
    </div>
    {lowered && <div role="status" data-testid="robot-default-limits">
      <PanelRow label="Robot limits" row="robot-limits"><LimitValues limits={planned} /></PanelRow>
    </div>}
    <PanelRow label={<Button size="sm" disabled={robotLimits} onClick={() => useEditorStore.getState().useRobotLimits()}>Use robot defaults</Button>} />
  </PanelSection>;
}

function WaypointsSection({ issues }: { issues: readonly PathIssue[] }) {
  const count = useEditorStore((s) => s.waypoints.length);
  return <PanelSection title="Waypoints" sectionId="waypoints" count={count || undefined} testid="path-waypoints"
    defaultOpen
    add={count > 0 ? { label: "Waypoint", ariaLabel: "Add waypoint", title: "Add a waypoint after the last", onClick: addWaypointAfterSelection } : undefined}>
    <WaypointList issues={issues} panel />
  </PanelSection>;
}

const TONES: Record<ItemTone, string> = {
  pack: "var(--tempo-line-hi)", rotation: "var(--tempo-teal)", aim: "var(--tempo-teal)", lock: "var(--tempo-green)",
  avoid: "var(--tempo-red)", keepIn: "var(--tempo-blue)", speed: "var(--tempo-orange)", crossing: "var(--tempo-orange)",
  extension: "var(--tempo-faint)", command: "var(--tempo-purple)",
};

function ItemsSection() {
  const measure = useMeasurements();
  const pack = usePackStore(selectActivePack);
  const commands = useBindingsStore((s) => s.bindings.commands);
  const differential = useRobotStore((s) => s.config.drivetrainType === "differential");
  const waypoints = useSteadyWaypoints();
  const rotTargets = useEditorStore((s) => s.rotTargets);
  const avoidZones = useEditorStore((s) => s.avoidZones);
  const enableZones = useEditorStore((s) => s.enableZones);
  const disableZones = useEditorStore((s) => s.disableZones);
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const current = useEditorStore(selectPathItem);
  const keepIn = useNames()("zone.keepIn");
  const rows = useMemo(() => {
    const byId = buildNamedCommandLookup(commands).byId;
    return pathItemRows({ waypoints, rotTargets, avoidZones, enableZones, disableZones, constraintZones }, pack, {
      angle: (rad) => measure.format(rad, "rad"),
      speed: (mps) => measure.format(mps, "m/s", 1),
      command: (id) => byId[id]?.label ?? id,
      keepIn: keepIn,
      differential,
    });
  }, [waypoints, rotTargets, avoidZones, enableZones, disableZones, constraintZones, pack, commands, measure, differential, keepIn]);
  const currentKey = current ? JSON.stringify(current) : null;
  return <PanelSection title="On this path" sectionId="items" defaultOpen={false} count={rows.length || undefined} testid="path-items">
    {rows.length === 0 ? <p className="right-panel__note">Nothing on this path yet.</p>
      : <div className="path-items" role="list" aria-label="Items on this path">
        {rows.map((row) => <div role="listitem" key={row.key}>
          <div className="path-items__entry">
            <button type="button" className="path-items__row" data-item-key={row.key}
              aria-current={JSON.stringify(row.item) === currentKey || undefined}
              onClick={() => useEditorStore.getState().selectItem(row.item)}>
              <span className="path-items__mark" style={{ "--path-item-tone": TONES[row.tone] } as CSSProperties} aria-hidden="true" />
              <span className="path-items__label">{row.label}</span>
              <span className="path-items__scope">{row.scope}</span>
            </button>
            <RemoveButton label={`Remove ${row.label}`} onClick={() => deletePathItem(row.item)} />
          </div>
        </div>)}
      </div>}
  </PanelSection>;
}
