import { useMeasurements } from "../../units/useMeasurements";
import { useNames } from "../../vocabulary/names";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useMemo, useState } from "react";
import { useEditorStore, type Waypoint } from "./pathEditorStore";
import { Select } from "../../components/form/Select";
import { Field } from "../../components/form/Field";
import { NumberField } from "../../components/form/NumberField";
import { UnitLengthField } from "../../components/form/UnitLengthField";
import { AddInline } from "../../components/inspector/AddInline";
import { IconButton } from "../../components/IconButton";
import { FormRow } from "../../components/form/FormRow";
import { Disclosure } from "../../components/layout/Disclosure";
import { InfoHint } from "../../components/InfoHint";
import { Toggle } from "../../components/form/Toggle";
import { RobotExtensionControls, type RobotExtensionMode } from "../robot/RobotExtensionControls";
import { InspectorRow } from "../../components/inspector/InspectorSection";
import { useRobotStore } from "../robot/robotStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { resolvedPackShapes } from "../packs/resolveShapes";
import { plannedLegExtensions, buildEffectMap } from "../bindings/extensionResolve";
import { destinationPoses, sortedPoses, usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { eligibleCrossingPoses, targetInsideTerrain, targetOnFartherCopy, terrainCenter } from "./terrainCrossingTargets";
import "./terrainCrossings.css";
import { RegionFields } from "./RegionFields";
import { RegionSourceSelect } from "./RegionSourceSelect";
import { Icon } from "../../components/Icon";

// optional settings for the way to a waypoint show their configuration in the collapsed header.

const KEEP_IN_NEAR_UNSUPPORTED = "Choose a game-pack area, rectangle or circle for the way to this waypoint.";

const hint: React.CSSProperties = { fontSize: "var(--fs-micro)", color: "var(--text-muted)", margin: "0 0 6px", lineHeight: 1.4 };

export function SegmentExtensionPane({ index, embedded = false }: { index: number; embedded?: boolean }) {
  const w = useEditorStore((s) => s.waypoints[index]);
  const allWps = useEditorStore((s) => s.waypoints);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const cmds = useBindingsStore((s) => s.bindings.commands);
  const exts = useRobotStore((s) => s.config.extensions ?? []);
  const resolved = useMemo(
    () => plannedLegExtensions(allWps, buildEffectMap(cmds, exts))[index] ?? null,
    [allWps, cmds, exts, index],
  );
  if (!w) return null;
  const mode: RobotExtensionMode = w.extensionMode ?? (w.extension ? "custom" : "auto");
  const controls = <RobotExtensionControls
        mode={mode}
        value={w.extension}
        onChange={(extensionMode, extension) => {
          const state = useEditorStore.getState();
          state.beginGesture();
          updateWaypoint(index, { extensionMode, extension });
          state.endGesture();
        }}
        resolved={resolved}
        compact={embedded}
        allowAuto={!embedded}
      />;
  if (embedded) return controls;
  return (
    <Disclosure title="Extension" summary={mode === "auto" ? undefined : mode === "none" ? "No extension" : "Custom"}
      defaultOpen={mode !== "auto"} marked={mode !== "auto"} testid="seg-extension">
      {controls}
    </Disclosure>
  );
}

export function SegmentKeepInPane({ index, embedded = false, onMove }: { index: number; embedded?: boolean; onMove?: (leg: number) => void }) {
  const vocab = useNames();
  const waypoints = useEditorStore((s) => s.waypoints);
  const w = waypoints[index];
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  if (!w) return null;
  const keepIn = w.keepIn;
  // control names read the keep-in in the editor's names; data-keep-in marks each for a fixed selector.
  const keep = vocab("zone.keepIn").toLowerCase();
  const controls = <>
      <InspectorRow label="On the way to">
        <Select aria-label={`${keep} ${index} waypoint`} data-keep-in="leg" value={String(index)} style={{ width: "100%" }}
          options={waypoints.flatMap((waypoint, leg) => leg > 0 ? [{ value: String(leg), label: `Waypoint ${leg}`, disabled: leg !== index && !!waypoint.keepIn }] : [])}
          onChange={(value) => {
            const leg = Number(value), state = useEditorStore.getState();
            if (leg === index || !state.waypoints[leg] || state.waypoints[leg].keepIn) return;
            state.beginGesture();
            state.updateWaypoint(index, { keepIn: null });
            state.updateWaypoint(leg, { keepIn });
            state.endGesture();
            onMove?.(leg);
          }} />
      </InspectorRow>
      {keepIn && <InspectorRow label="Area">
        <RegionSourceSelect ariaLabel={`${keep} ${index} area`} keep value={keepIn.kind === "near" ? { kind: "zone", id: keepIn.id } : keepIn}
          onChange={(region) => { if (region.kind !== "square") updateWaypoint(index, { keepIn: region }); }} />
      </InspectorRow>}
      {keepIn?.kind === "near" && <p style={hint} role="alert">{KEEP_IN_NEAR_UNSUPPORTED}</p>}
      {(keepIn?.kind === "rect" || keepIn?.kind === "circle") && <RegionFields region={keepIn} prefix={keep}
        onChange={(region) => { if (region.kind !== "square") updateWaypoint(index, { keepIn: region }); }} />}
  </>;
  if (embedded) return controls;
  return (
    <Disclosure title={`${vocab("zone.keepIn")} · To Waypoint ${index}`} hint="Keeps the way to this waypoint inside the area. Named game-pack areas use their rectangular bounds. Avoid areas apply to the whole path."
      summary={keepIn == null ? undefined : keepIn.kind === "zone" ? keepIn.id : ({ near: "Unsupported", rect: "Rectangle", circle: "Circle" } as const)[keepIn.kind]}
      defaultOpen={!!keepIn} marked={!!keepIn} testid="seg-constraints"
      right={keepIn && <IconButton size="sm" variant="ghost" aria-label={`Remove ${keep} ${index}`} title={`Remove ${keep}`} data-keep-in="remove" onClick={() => updateWaypoint(index, { keepIn: null })}><Icon name="close" size={14} /></IconButton>}>
      {controls}
    </Disclosure>
  );
}

/** ordered, stackable per-segment opt-in to drive through terrain. */
export function SegmentCrossingsPane({ index, sideBySide = false, crossingIndex, onReorder }: {
  index: number; sideBySide?: boolean; crossingIndex?: number; onReorder?: (index: number) => void;
}) {
  const w = useEditorStore((s) => s.waypoints[index]);
  const previous = useEditorStore((s) => s.waypoints[index - 1]);
  const updateWaypoint = useEditorStore((s) => s.updateWaypoint);
  const pack = usePackStore(selectActivePack);
  const poses = usePoseStore((s) => s.poses);
  const measure = useMeasurements();
  const units = useSettingsStore((s) => s.units);
  const [open, setOpen] = useState((w?.crossings?.length ?? 0) > 0);
  const terrainIds = useMemo(() => pack
    ? [...new Set(resolvedPackShapes(pack).filter((shape) => shape.bucket === "terrain").map((shape) => shape.id))]
    : [], [pack]);
  if (!w) return null;
  const crossings = w.crossings ?? [];
  const setCrossings = (next: NonNullable<Waypoint["crossings"]>) => updateWaypoint(index, { crossings: next });
  const updateCrossing = (i: number, patch: Partial<NonNullable<Waypoint["crossings"]>[number]>) =>
    setCrossings(crossings.map((c, j) => {
      if (j !== i) return c;
      const next = { ...c, ...patch };
      return next.target ? { ...next, allowanceM: 0 } : next;
    }));
  const moveCrossing = (i: number, dir: -1 | 1) => {
    const j = i + dir;
    if (j < 0 || j >= crossings.length) return;
    const next = crossings.slice();
    [next[i], next[j]] = [next[j], next[i]];
    setCrossings(next);
    onReorder?.(j);
  };

  const add = () => {
    setCrossings([...crossings, { terrainId: terrainIds[0] ?? "", allowanceM: 0 }]); setOpen(true);
  };
  const content = (
      <div className="terrain-crossings">
        {crossings.map((c, i) => {
          if (crossingIndex != null && crossingIndex !== i) return null;
          const center = pack ? terrainCenter(pack, c.terrainId, previous ?? w, w) : undefined;
          const eligible = pack ? eligibleCrossingPoses(pack, c.terrainId, destinationPoses(sortedPoses(poses))) : [];
          const isCenter = center != null && c.target?.xM === center.xM && c.target.yM === center.yM;
          const positionOnly = !!c.target?.poseId && c.target.usePoseHeading === undefined;
          const poseHeading = !!c.target?.poseId && c.target.usePoseHeading !== undefined;
          const linkedPose = c.target?.poseId ? poses[c.target.poseId] : undefined;
          const selectedTarget = c.target?.poseId ? `${positionOnly ? "position" : "pose"}:${c.target.poseId}` : !c.target ? "automatic" : isCenter ? "center" : "custom";
          const missingChoice = c.target?.poseId && !eligible.some((pose) => pose.id === c.target!.poseId);
          const invalid = c.target && pack && !targetInsideTerrain(pack, c.terrainId, c.target);
          const farCopy = !invalid && c.target && pack && previous && targetOnFartherCopy(pack, c.terrainId, c.target, previous, w);
          const setTargetPosition = (xM: number, yM: number) => updateCrossing(i, {
            target: { xM, yM, ...(c.target?.headingRad !== undefined ? { headingRad: c.target.headingRad } : {}) },
          });
          const setTerrain = (terrainId: string) => {
            const nextCenter = selectedTarget === "center" && pack ? terrainCenter(pack, terrainId, previous ?? w, w) : undefined;
            updateCrossing(i, { terrainId, ...(nextCenter ? { target: { ...c.target, ...nextCenter } } : {}) });
          };
          const embedded = crossingIndex != null;
          return <section key={i} className={`terrain-crossing${embedded ? " terrain-crossing--editor" : ""}`} aria-label={`Crossing ${i + 1}`}>
          <div className="terrain-crossing__header">
            <span className="terrain-crossing__ordinal">{embedded ? "Terrain" : i + 1}</span>
            {terrainIds.includes(c.terrainId) ? (
              <Select value={c.terrainId} style={{ flex: 1 }} aria-label={`crossing ${i} terrain id`}
                onChange={setTerrain}
                options={terrainIds.map((id) => ({ value: id, label: id }))} />
            ) : (
              <Field label="" layout="stack" value={c.terrainId} style={{ flex: 1, margin: 0 }}
                inputProps={{ "aria-label": `crossing ${i} terrain id`, placeholder: "terrain id" } as React.InputHTMLAttributes<HTMLInputElement>}
                onChange={setTerrain} />
            )}
            {(!embedded || crossings.length > 1) && <div className="terrain-crossing__order">
              {embedded && <span>Crossing {i + 1} of {crossings.length}</span>}
              <IconButton size="sm" variant="ghost" aria-label={`move crossing ${i} up`} title="Move earlier" disabled={i === 0} onClick={() => moveCrossing(i, -1)}><Icon name="arrow-up" size={14} /></IconButton>
              <IconButton size="sm" variant="ghost" aria-label={`move crossing ${i} down`} title="Move later" disabled={i === crossings.length - 1} onClick={() => moveCrossing(i, 1)}><Icon name="arrow-down" size={14} /></IconButton>
            </div>}
            {!embedded && <IconButton size="sm" variant="ghost" aria-label={`Remove crossing ${i}`} title="Remove crossing" onClick={() => setCrossings(crossings.filter((_, j) => j !== i))}><Icon name="close" size={14} /></IconButton>}
          </div>
          <InspectorRow stack={embedded} label={<>Target<InfoHint text="Saved waypoints are offered when their position lies on this terrain. Selecting one uses its position and rotation. Position-only references keep their heading setting; selecting the waypoint again includes its rotation." /></>}>
            <Select value={selectedTarget} aria-label={`crossing ${i} target`} style={{ flex: 1 }}
              options={[
                { value: "automatic", label: "Automatic" },
                ...(center ? [{ value: "center", label: "Terrain center" }] : []),
                { value: "custom", label: "Custom point" },
                ...eligible.map((pose) => ({ value: `pose:${pose.id}`, label: pose.name })),
                ...(positionOnly ? [{ value: selectedTarget, label: `${linkedPose?.name ?? "Missing pose"} (position only)`, disabled: true }] : []),
                ...(missingChoice && !positionOnly ? [{ value: selectedTarget, label: linkedPose?.name ?? "Missing pose", disabled: true }] : []),
              ]}
              onChange={(value) => {
                if (value === "automatic") { updateCrossing(i, { target: undefined, allowanceM: c.target ? 0 : c.allowanceM }); return; }
                if (value === "center" && center) { setTargetPosition(center.xM, center.yM); return; }
                if (value === "custom") { setTargetPosition(c.target?.xM ?? center?.xM ?? w.x, c.target?.yM ?? center?.yM ?? w.y); return; }
                if (!value.startsWith("pose:")) return;
                const pose = poses[value.slice(5)];
                if (pose?.kind === "waypoint") updateCrossing(i, { target: { xM: pose.x, yM: pose.y, poseId: pose.id, headingRad: pose.headingRad, usePoseHeading: true } });
              }} />
          </InspectorRow>
          {c.target ? <>
            <div className="terrain-crossing__coordinates">
              <UnitLengthField label="X" inlineLabel valueM={c.target.xM} unit={units} ariaLabel={`crossing ${i} target x`} style={{ margin: 0, minWidth: 0 }}
                onChangeM={(xM) => setTargetPosition(xM, c.target!.yM)} />
              <UnitLengthField label="Y" inlineLabel valueM={c.target.yM} unit={units} ariaLabel={`crossing ${i} target y`} style={{ margin: 0, minWidth: 0 }}
                onChangeM={(yM) => setTargetPosition(c.target!.xM, yM)} />
            </div>
            <div className="terrain-crossing__heading">
              {poseHeading ? <Toggle label="Override heading" ariaLabel={`crossing ${i} override heading`} checked={!c.target.usePoseHeading} disabled={!linkedPose}
                hint="Unchecked follows the saved pose's heading. An override changes only this crossing. The heading is reached before entry and held until the robot clears the terrain; travel direction is independent of robot facing."
                onChange={(override) => {
                  if (!linkedPose) return;
                  updateCrossing(i, { target: { ...c.target!, usePoseHeading: !override,
                    headingRad: override ? c.target!.headingRad ?? linkedPose.headingRad : linkedPose.headingRad,
                  } });
                }} /> : <Toggle label="Require heading" ariaLabel={`crossing ${i} require heading`} checked={c.target.headingRad !== undefined}
                hint="Unchecked keeps the heading at terrain entry. A required heading is reached before entry and held until the robot clears the terrain. Travel direction is independent of robot facing."
                onChange={(checked) => {
                  const { headingRad: _heading, ...target } = c.target!;
                  const incoming = previous?.heading;
                  updateCrossing(i, { target: checked ? { ...target, headingRad: incoming && typeof incoming === "object" && "fixedRad" in incoming ? incoming.fixedRad : 0 } : target });
                }} />}
              {c.target.headingRad !== undefined && (poseHeading && c.target.usePoseHeading
                ? <span aria-label={`crossing ${i} pose heading`} style={{ font: "var(--fs-small) var(--font-mono)", color: "var(--tempo-muted)" }}>{measure.format(c.target.headingRad, "rad")}</span>
                : <NumberField value={c.target.headingRad} step={1} detent={45} si="rad"
                ariaLabel={`crossing ${i} heading angle`} onChange={(headingRad) => updateCrossing(i, { target: { ...c.target!, headingRad } })} />
              )}
            </div>
            {invalid && <div className="terrain-crossing__error" role="alert">Target is outside {c.terrainId}.</div>}
            {farCopy && <div className="terrain-crossing__error" role="alert">Target is on a copy of {c.terrainId} farther from this leg than the copy it crosses.</div>}
          </> : <FormRow label={<>Crossing depth<InfoHint text="Moves the automatic crossing point inward from the near edge toward the terrain center when the direct route misses it. Depth is capped at the distance to the center. Direct intersections are unchanged. Use Target to require an exact position." /></>}>
            <UnitLengthField valueM={c.allowanceM / 2} unit={units} minM={0} ariaLabel={`crossing ${i} depth`} style={{ margin: 0, width: 110 }}
              onChangeM={(depth) => { if (Number.isFinite(depth * 2)) updateCrossing(i, { allowanceM: depth * 2 }); }} />
          </FormRow>}
          </section>;
        })}
      </div>
  );
  if (crossingIndex != null) return content;
  if (sideBySide) return <section data-testid="seg-crossings" className="path-properties__crossing-section">
    <div className="path-properties__crossing-title">
      <h4 className="path-properties__group-title">Terrain crossings</h4>
      <IconButton size="sm" variant="ghost" aria-label="Add crossing" title="Add terrain crossing" onClick={add}><Icon name="plus" size={14} /></IconButton>
    </div>
    {crossings.length ? content : <span className="path-properties__notice">None</span>}
  </section>;
  return <Disclosure title="Terrain crossings" summary={crossings.length > 0 ? String(crossings.length) : undefined}
    hint="Crossings apply on the way to this waypoint, in order. Automatic chooses where to cross; a target requires a straight crossing through that point. Targets without rotation settings allow flow-through junctions. Crossing rotation keeps the robot stopped at this waypoint and the one before. An unreachable target produces a planning error."
    open={open} onToggle={setOpen} marked={crossings.length > 0} testid="seg-crossings"
    right={<AddInline aria-label="Add crossing" onClick={add} />}>{content}</Disclosure>;
}
