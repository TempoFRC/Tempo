import { toleranceRadians } from "./angleStorage";
// a waypoint's arrival tolerance, and the phases a path's command markers run in.
import { useEditorStore, type Waypoint } from "./pathEditorStore";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { NumberField } from "../../components/form/NumberField";
import { PanelRow } from "../../components/panel/RightPanel";
import { useNames } from "../../vocabulary/names";
import { useMeasurements } from "../../units/useMeasurements";

/** when a path's command runs on the way to its waypoint, in the order the robot meets them. */
export const COMMAND_TIMINGS = [
  { value: "before", label: "Before leaving" }, { value: "during", label: "While driving" },
  { value: "at", label: "At" }, { value: "after", label: "After arriving" },
];

/** the tolerance a robot arrives within unless its code sets another: 5 cm and 3 degrees. */
const ROBOT_TOLERANCE = { transM: 0.05, rotRad: 3 * (Math.PI / 180) };

/**
 * a waypoint's arrival tolerance: Default leaves it to the robot, whose
 * values show under the choice; Custom sets both errors.
 */
export function SegmentTolerance({ index }: { index: number }) {
  const names = useNames();
  const measure = useMeasurements();
  const w = useEditorStore((s) => s.waypoints[index]);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  if (!w) return null;
  const update = (patch: Partial<Waypoint>) => updateWaypoint(index, patch);
  const name = names("arrival.tolerance");
  // data-row marks the rows for a fixed selector; their names follow Simple names.
  return (
    <div data-row="arrival-tolerance" className="waypoint-panel__group">
      <PanelRow label={name}>
        <SegmentedControl size="sm" ariaLabel={name} value={w.tolerance ? "custom" : "default"}
          options={[{ value: "default", label: "Default" }, { value: "custom", label: "Custom" }]}
          onChange={(value) => {
            if ((value === "custom") === !!w.tolerance) return;
            const state = useEditorStore.getState();
            state.beginGesture();
            update({ tolerance: value === "custom" ? { transM: 0.05, rotRad: 2 * (Math.PI / 180) } : null });
            state.endGesture();
          }} />
      </PanelRow>
      {w.tolerance
        ? <PanelRow label="Position · rotation">
          {/* the position error, then the rotation error. */}
          <span className="waypoint-panel__inline waypoint-panel__tolerance">
            <NumberField ariaLabel={`${name} position error`} label="Position error" value={w.tolerance.transM} step={0.01} si="m" width={64}
              onChange={(n) => update({ tolerance: { ...w.tolerance!, transM: Math.max(0, n) } })} />
            <NumberField ariaLabel={`${name} rotation error`} label="Rotation error" value={toleranceRadians(w.tolerance)} step={1} si="rad" width={64}
              onChange={(n) => update({ tolerance: { transM: w.tolerance!.transM, rotRad: Math.max(0, n) } })} />
          </span>
        </PanelRow>
        : <PanelRow label="Position · rotation">
          <span className="waypoint-panel__value" data-testid="tolerance-default">
            {measure.format(ROBOT_TOLERANCE.transM, "m")} · {measure.format(ROBOT_TOLERANCE.rotRad, "rad")}</span>
        </PanelRow>}
    </div>
  );
}
