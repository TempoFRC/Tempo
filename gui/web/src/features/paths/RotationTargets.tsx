import { rotationRadians, turnRateRadians } from "./angleStorage";
import { useNames } from "../../vocabulary/names";
import { MIN_AIM_WINDOW, useEditorStore, type AimMarker, type HeadingMarker, type RotTargetPatch } from "./pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePoseStore, sortedPoses } from "../poses/poseStore";
import { InspectorRow } from "../../components/inspector/InspectorSection";
import { InfoHint } from "../../components/InfoHint";
import { NumberField } from "../../components/form/NumberField";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Select } from "../../components/form/Select";
import type { ReactNode } from "react";
import "./rotationTargets.css";

/** spread successive new targets along a segment so they don't stack at one spot. */
const STAGGER = [0.5, 0.25, 0.75, 0.35, 0.65, 0.5];

const CUSTOM_POINT = "__custom";
const MISSING_POINT = "__missing";

export function addRotTargetForSegment(segment: number) {
  const s = useEditorStore.getState();
  const existing = s.rotTargets.filter((r) => r.segment === segment).length;
  s.addRotTarget(segment, STAGGER[Math.min(existing, STAGGER.length - 1)], Math.PI / 2);
}

const percent = (fraction: number) => Math.round(fraction * 100);

/** where an aim's window lies on the way to its waypoint: "from 20% to 70%", or "from 20%" when it runs to the waypoint. */
export function aimWindowText(r: AimMarker): string {
  return r.until < 1 ? `from ${percent(r.at)}% to ${percent(r.until)}%` : `from ${percent(r.at)}%`;
}

/** one marker's editor, hosted by the Rotation targets flyout: a rotation target or an aim. */
export function RotationTargetRow({ target: r, ordinal, selected, onSelect, onUpdate, onKind }: {
  target: HeadingMarker;
  ordinal: number;
  selected: boolean;
  onSelect?: () => void;
  onUpdate: (patch: RotTargetPatch) => void;
  onKind: (kind: HeadingMarker["kind"]) => void;
}) {
  const name = useNames();
  const angularUnit = useSettingsStore((s) => s.angularUnit);
  const turnRate = <NumberField key={angularUnit} value={turnRateRadians(r) ?? 0}
    step={angularUnit === "rad" ? 0.1 : 10} ariaLabel="turn rate cap" width={66} si="rad/s"
    onChange={(n) => onUpdate({ turnRateRadPerSec: n > 0 ? n : null })} />;
  const turnLabel = <>Turn rate limit<InfoHint text="Maximum rotation speed toward this heading. Zero adds no limit of its own." /></>;
  return (
    <div data-testid={`rot-row-${r.id}`} className="rotation-target rotation-target--editor" data-selected={selected || undefined}
      aria-label={`Rotation target ${ordinal}`} onClick={onSelect} onFocusCapture={onSelect}>
      <div className="rotation-target__header">
        <SegmentedControl size="sm" ariaLabel={`rotation target ${ordinal} mode`} value={r.kind}
          style={{ display: "grid", gridTemplateColumns: "1fr 1fr", width: "100%" }}
          onChange={(v) => onKind(v as HeadingMarker["kind"])}
          options={[{ value: "angle", label: "Rotation target" }, { value: "aim", label: name("heading.face") }]} />
      </div>
      {r.kind === "angle" ? <>
        <div className="rotation-target__limits">
          <InspectorRow label="Rotation">
            <NumberField value={rotationRadians(r)} step={1} detent={45} ariaLabel="rotation angle" width={72} si="rad"
              onChange={(n) => onUpdate({ rad: n })} />
          </InspectorRow>
          <InspectorRow label={turnLabel}>{turnRate}</InspectorRow>
        </div>
        <FractionSlider label="Position" ariaLabel="rotation position" value={r.at} onChange={(at) => onUpdate({ at })} />
      </> : <AimFields target={r} onUpdate={onUpdate} turnRate={<InspectorRow label={turnLabel}>{turnRate}</InspectorRow>} />}
    </div>
  );
}

/** an aim's point, a saved pose or landmark or custom coordinates, and its window on the way to its waypoint. */
function AimFields({ target: r, onUpdate, turnRate }: { target: AimMarker; onUpdate: (patch: RotTargetPatch) => void; turnRate: ReactNode }) {
  const units = useSettingsStore((s) => s.units);
  const poses = usePoseStore((s) => s.poses);
  const list = sortedPoses(poses);
  const known = r.poseId == null || poses[r.poseId] != null;
  const value = r.poseId == null ? CUSTOM_POINT : known ? r.poseId : MISSING_POINT;
  return <>
    <InspectorRow label={<>Point<InfoHint text="Aim at a saved waypoint or landmark, which this aim follows when it moves, or at custom coordinates." /></>}>
      <Select aria-label="aim point source" value={value} style={{ width: "100%" }}
        options={[
          { value: CUSTOM_POINT, label: "Custom point" },
          ...(known ? [] : [{ value: MISSING_POINT, label: "Missing point", disabled: true }]),
          ...list.map((p) => ({ value: p.id, label: p.name })),
        ]}
        onChange={(v) => {
          if (v === CUSTOM_POINT) onUpdate({ poseId: null });
          else if (poses[v]) onUpdate({ poseId: v, aimX: poses[v].x, aimY: poses[v].y });
        }} />
    </InspectorRow>
    {r.poseId == null && <div className="rotation-target__coordinates">
      <UnitLengthField compact label="Aim X" valueM={r.aimX} unit={units} ariaLabel="aim x" style={{ margin: 0 }}
        onChangeM={(n) => onUpdate({ aimX: n })} />
      <UnitLengthField compact label="Aim Y" valueM={r.aimY} unit={units} ariaLabel="aim y" style={{ margin: 0 }}
        onChangeM={(n) => onUpdate({ aimY: n })} />
    </div>}
    {turnRate}
    <FractionSlider label="Starts" ariaLabel="aim start" value={r.at} max={r.at >= 1 ? 1 : r.until - MIN_AIM_WINDOW}
      onChange={(at) => onUpdate({ at: Math.min(at, r.until - MIN_AIM_WINDOW) })} />
    <FractionSlider label="Ends" ariaLabel="aim end" value={r.until} min={Math.min(1, r.at + MIN_AIM_WINDOW)}
      onChange={(until) => onUpdate({ until: Math.max(until, r.at + MIN_AIM_WINDOW) })} />
  </>;
}

/** a fraction of the way to the waypoint, picked in whole percent. */
function FractionSlider({ label, ariaLabel, value, onChange, min = 0, max = 1 }: {
  label: string; ariaLabel: string; value: number; onChange: (fraction: number) => void; min?: number; max?: number;
}) {
  return <label className="rotation-target__position">
    <span className="rotation-target__position-label"><span>{label}</span><span>{percent(value)}% of the way here</span></span>
    <input type="range" min={Math.ceil(min * 100)} max={Math.floor(max * 100)} value={percent(value)} aria-label={ariaLabel}
      aria-valuetext={`${percent(value)}% of the way here`}
      onChange={(e) => onChange(Number(e.target.value) / 100)} />
  </label>;
}
