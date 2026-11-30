// the editor for one selected path item, in a single panel section titled with
// its kind. What each one rides on ("On the way to") sits first; the panel's
// head removes it.
import { useMemo, type ReactNode } from "react";
import { useShallow } from "zustand/react/shallow";
import { useMeasurements } from "../../units/useMeasurements";
import { PanelSection } from "../../components/panel/RightPanel";
import { InspectorRow } from "../../components/inspector/InspectorSection";
import { Select } from "../../components/form/Select";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Field } from "../../components/form/Field";
import { Button } from "../../components/Button";
import { navigate } from "../../app/router";
import { useNames } from "../../vocabulary/names";
import { isHolonomic, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { matchingExtension } from "../bindings/extensionResolve";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { useBindingsStore } from "../bindings/bindingsStore";
import { isHeadingMarker, useEditorStore, type EventMarker, type PathItem, type RotTarget } from "./pathEditorStore";
import { RegionFields } from "./RegionFields";
import { RegionSourceSelect } from "./RegionSourceSelect";
import { SegmentCrossingsPane, SegmentExtensionPane, SegmentKeepInPane } from "./SegmentSettings";
import { RotationTargetRow } from "./RotationTargets";
import { rotationRadians } from "./angleStorage";
import { CommandPicker } from "./CommandPicker";
import { COMMAND_TIMINGS } from "./SegmentCommands";
import { OptionalNumberField } from "./OptionalNumberField";
import { effectiveAngularLimits, zoneLegs } from "./pathLimits";
import { waypointLabel } from "./pathFormat";
import { itemExists, itemKey, itemLeg, packDefaultIds, regionName } from "./pathItems";
import { useSteadyWaypoints } from "./useSteadyWaypoints";
import "./rotationTargets.css";

/** an item's kind and name for the panel head, or null when the item is gone. */
export function usePathItemHead(item: PathItem | null): { kind: string; name: string } | null {
  const measure = useMeasurements();
  const vocab = useNames();
  const pack = usePackStore(selectActivePack);
  const presets = useRobotStore((s) => s.config.extensions);
  const commands = useBindingsStore((s) => s.bindings.commands);
  return useEditorStore(useShallow((s) => {
    if (!item || !itemExists(s, item, pack, s)) return null;
    const leg = itemLeg(s, item);
    switch (item.kind) {
      case "packDefaults": return { kind: "Game-pack defaults", name: pack?.name ?? "Game pack" };
      case "avoid": return { kind: "Avoid zone", name: `Avoid ${item.index + 1} · ${regionName(s.avoidZones[item.index])}` };
      case "keepIn": return { kind: `${vocab("zone.keepIn")} zone`, name: `To ${waypointLabel(leg)}` };
      case "zone": return { kind: "Speed zone", name: s.constraintZones.find((zone) => zone.id === item.id)?.name || "Unnamed speed zone" };
      case "crossing": return { kind: "Terrain crossing", name: s.waypoints[leg].crossings![item.index].terrainId || "Choose terrain" };
      case "extension": {
        const w = s.waypoints[leg];
        return { kind: "Extension", name: w.extensionMode === "none" ? "No extension"
          : matchingExtension(w.extension, presets ?? [])?.name ?? "Custom dimensions" };
      }
      case "command": {
        const event = s.waypoints[leg].events!.find((e) => e.id === item.eventId)!;
        return { kind: "Command", name: event.name ? buildNamedCommandLookup(commands).byId[event.name]?.label ?? event.name : "Unassigned command" };
      }
      case "rot": {
        const r = s.rotTargets.find((target) => target.id === item.id)!;
        if (r.kind === "angle") return { kind: "Rotation target", name: `Target ${measure.format(rotationRadians(r), "rad")}` };
        if (r.kind === "aim") return { kind: "Aim", name: `${vocab("heading.face")} · ${measure.format(r.aimX, "m", 2)}, ${measure.format(r.aimY, "m", 2)}` };
        return { kind: r.kind === "lock" ? "Rotation lock" : "Rotation key", name: r.kind === "lock" ? "Lock" : "Key" };
      }
    }
  }));
}

export function PathItemPanel({ item }: { item: PathItem }) {
  const head = usePathItemHead(item);
  const pathId = useEditorStore((s) => s.pathId);
  if (!head) return null;
  return <PanelSection title={head.kind} sectionId="item" testid={`item-${item.kind}`}>
    <div className="path-properties path-properties--document path-item path-detail-editor" data-item-panel={itemKey(item)}>
      {/* a field's uncommitted text belongs to the item it was typed for, never to the next one selected. */}
      <ItemBody key={`${pathId}:${itemKey(item)}`} item={item} />
    </div>
  </PanelSection>;
}

function ItemBody({ item }: { item: PathItem }): ReactNode {
  switch (item.kind) {
    case "packDefaults": return <PackDefaults />;
    case "avoid": return <AvoidZone index={item.index} />;
    case "keepIn": return <KeepIn waypointId={item.waypointId} />;
    case "zone": return <SpeedZone id={item.id} />;
    case "crossing": return <Crossing waypointId={item.waypointId} index={item.index} />;
    case "extension": return <Extension waypointId={item.waypointId} />;
    case "command": return <Command index={item.index} eventId={item.eventId} />;
    case "rot": return <Rotation id={item.id} />;
  }
}

/** a select of the waypoints after the start, by label, for what an item rides on. */
function LegSelect({ ariaLabel, value, onChange, disabled }: {
  ariaLabel: string; value: number; onChange: (leg: number) => void; disabled?: (leg: number) => boolean;
}) {
  const waypoints = useSteadyWaypoints();
  return <InspectorRow label="On the way to">
    <Select aria-label={ariaLabel} value={String(value)}
      options={waypoints.flatMap((_, leg) => leg > 0 ? [{ value: String(leg), label: waypointLabel(leg), disabled: leg !== value && (disabled?.(leg) ?? false) }] : [])}
      onChange={(next) => onChange(Number(next))} />
  </InspectorRow>;
}

function PackDefaults() {
  const pack = usePackStore(selectActivePack);
  const enabled = useEditorStore((s) => s.enableZones);
  const disabled = useEditorStore((s) => s.disableZones);
  const ids = useMemo(() => packDefaultIds(pack, { enableZones: enabled, disableZones: disabled }), [pack, enabled, disabled]);
  const set = useEditorStore((s) => s.setAvoidance);
  return <>{ids.map((zoneId) => <InspectorRow key={zoneId} label={zoneId}>
    <Select aria-label={`avoid zone ${zoneId}`} value={disabled.includes(zoneId) ? "off" : enabled.includes(zoneId) ? "on" : "default"}
      options={[{ value: "default", label: "Use game pack" }, { value: "on", label: "Avoid" }, { value: "off", label: "Allow through" }]}
      onChange={(value) => set({
        enableZones: [...enabled.filter((entry) => entry !== zoneId), ...(value === "on" ? [zoneId] : [])],
        disableZones: [...disabled.filter((entry) => entry !== zoneId), ...(value === "off" ? [zoneId] : [])],
      })} />
  </InspectorRow>)}</>;
}

function AvoidZone({ index }: { index: number }) {
  const zones = useEditorStore((s) => s.avoidZones);
  const set = useEditorStore((s) => s.setAvoidance);
  const region = zones[index];
  if (!region) return null;
  const change = (next: typeof region) => set({ avoidZones: zones.map((value, i) => i === index ? next : value) });
  return <>
    <InspectorRow label="Area">
      <RegionSourceSelect ariaLabel={`avoid ${index} shape`} value={region} onChange={change} />
    </InspectorRow>
    {region.kind === "zone" ? <InspectorRow label="Shape"><span className="path-item__text">From the game pack</span></InspectorRow>
      : <RegionFields region={region} prefix={`avoid ${index}`} onChange={change} />}
  </>;
}

function KeepIn({ waypointId }: { waypointId: string }) {
  const leg = useEditorStore((s) => s.waypoints.findIndex((w) => w.id === waypointId));
  if (leg < 1) return null;
  return <SegmentKeepInPane index={leg} embedded
    onMove={(next) => useEditorStore.getState().selectItem({ kind: "keepIn", waypointId: useEditorStore.getState().waypoints[next].id! })} />;
}

function SpeedZone({ id }: { id: string }) {
  const angularUnit = useSettingsStore((s) => s.angularUnit);
  const measure = useMeasurements();
  const zone = useEditorStore((s) => s.constraintZones.find((entry) => entry.id === id));
  const waypoints = useSteadyWaypoints();
  const maxV = useEditorStore((s) => s.maxV);
  const maxOmega = useEditorStore((s) => s.maxOmega);
  const maxAlpha = useEditorStore((s) => s.maxAlpha);
  const config = useRobotStore((s) => s.config);
  const angular = effectiveAngularLimits({ maxOmega, maxAlpha });
  const store = useEditorStore.getState();
  if (!zone) return null;
  const legs = zoneLegs({ waypoints }, zone);
  const percent = (key: "startT" | "endT", label: string, aria: string) => <InspectorRow label={label}>
    <OptionalNumberField value={Math.round(zone[key] * 100)} ariaLabel={aria} si="%" min={0} max={100} width={64}
      onChange={(value) => {
        if (value == null) return;
        const t = Math.max(0, Math.min(1, value / 100));
        store.updateZone(zone.id, key === "startT" ? { startT: Math.min(t, zone.endT) } : { endT: Math.max(t, zone.startT) });
      }} />
  </InspectorRow>;
  return <>
    <InspectorRow label="Name">
      <Field value={zone.name} style={{ margin: 0 }} inputProps={{ "aria-label": "zone name" }}
        onChange={(name) => store.updateZone(zone.id, { name })} />
    </InspectorRow>
    {percent("startT", "Start (%)", "zone start")}
    {percent("endT", "End (%)", "zone end")}
    <InspectorRow label={`Velocity (${measure.unit("m/s")})`}>
      <OptionalNumberField value={zone.maxVel ?? null} ariaLabel="zone max vel" si="m/s" placeholder={String(maxV)} min={0.01}
        onChange={(value) => store.updateZone(zone.id, { maxVel: value })} />
    </InspectorRow>
    <InspectorRow label={`Acceleration (${measure.unit("m/s²")})`}>
      <OptionalNumberField value={zone.maxAccel ?? null} ariaLabel="zone max accel" si="m/s²" placeholder="path" min={0.01}
        onChange={(value) => store.updateZone(zone.id, { maxAccel: value })} />
    </InspectorRow>
    {isHolonomic(config.drivetrainType) && ([
      ["Angular velocity", "zone max angular velocity", "maxAngVel", "maxOmega", "s"],
      ["Angular acceleration", "zone max angular acceleration", "maxAngAccel", "maxAlpha", "s²"],
    ] as const).map(([label, aria, key, resolved, denominator]) => <InspectorRow label={`${label} (${measure.unit(`rad/${denominator}`)})`} key={key}>
      <OptionalNumberField key={angularUnit} value={zone[key] == null ? null : zone[key]!}
        ariaLabel={aria} si={`rad/${denominator}`} displayPrecision={2}
        placeholder={Number.isFinite(angular[resolved]) && angular[resolved] > 0 ? String(angular[resolved]) : "path"} min={0}
        onChange={(value) => store.updateZone(zone.id, { [key]: value == null ? null : value })} />
    </InspectorRow>)}
    <p className="path-properties__notice">{legs.length === 0 ? "Applies on the way to no waypoint."
      : `Applies on the way to ${legs.map(waypointLabel).join(", ")}.`}</p>
  </>;
}

function Crossing({ waypointId, index }: { waypointId: string; index: number }) {
  const leg = useEditorStore((s) => s.waypoints.findIndex((w) => w.id === waypointId));
  if (leg < 1) return null;
  const select = (wp: string, i: number) => useEditorStore.getState().selectItem({ kind: "crossing", waypointId: wp, index: i });
  return <>
    <LegSelect ariaLabel="terrain crossing waypoint" value={leg} onChange={(next) => {
      const state = useEditorStore.getState();
      const from = state.waypoints[leg], to = state.waypoints[next];
      if (next === leg || !to || next < 1 || !from.crossings?.[index]) return;
      const destination = to.crossings ?? [];
      state.beginGesture();
      state.updateWaypoint(leg, { crossings: from.crossings.filter((_, i) => i !== index) });
      state.updateWaypoint(next, { crossings: [...destination, from.crossings[index]] });
      state.endGesture();
      select(to.id!, destination.length);
    }} />
    <SegmentCrossingsPane index={leg} crossingIndex={index} onReorder={(next) => select(waypointId, next)} />
  </>;
}

const assigned = (w: { extensionMode?: string; extension?: unknown }) => w.extensionMode === "none"
  || w.extensionMode === "custom" || (w.extensionMode == null && !!w.extension);

function Extension({ waypointId }: { waypointId: string }) {
  const leg = useEditorStore((s) => s.waypoints.findIndex((w) => w.id === waypointId));
  if (leg < 1) return null;
  return <div className="path-region path-extension">
    <LegSelect ariaLabel="extension waypoint" value={leg} disabled={(next) => assigned(useEditorStore.getState().waypoints[next])}
      onChange={(next) => {
        const state = useEditorStore.getState();
        if (next === leg || next < 1 || !state.waypoints[next] || assigned(state.waypoints[next])) return;
        const { extensionMode, extension } = state.waypoints[leg];
        state.beginGesture();
        state.updateWaypoint(leg, { extensionMode: undefined, extension: undefined });
        state.updateWaypoint(next, { extensionMode, extension });
        state.endGesture();
        state.selectItem({ kind: "extension", waypointId: state.waypoints[next].id! });
      }} />
    <SegmentExtensionPane index={leg} embedded />
  </div>;
}

function Command({ index, eventId }: { index: number; eventId: string }) {
  const event = useEditorStore((s) => s.waypoints[index]?.events?.find((e) => e.id === eventId));
  const store = useEditorStore.getState();
  if (!event) return null;
  const update = (patch: Partial<EventMarker>) => store.updateEvent(index, eventId, patch);
  return <>
    <LegSelect ariaLabel="command waypoint" value={index} onChange={(next) => {
      const state = useEditorStore.getState();
      if (next === index || next < 1 || !state.waypoints[next]) return;
      state.beginGesture();
      state.deleteEvent(index, eventId);
      state.addEvent(next);
      const added = useEditorStore.getState().waypoints[next].events!.at(-1)!;
      const { id: _id, ...rest } = event;
      state.updateEvent(next, added.id, rest);
      state.endGesture();
      state.selectItem({ kind: "command", index: next, eventId: added.id });
    }} />
    <InspectorRow label="Command" stack>
      <CommandPicker ariaLabel="command name" value={event.name} onChange={(name) => update({ name })} />
    </InspectorRow>
    <InspectorRow label="When">
      <Select aria-label="when" value={event.phase} options={COMMAND_TIMINGS}
        onChange={(phase) => update({ phase: phase as EventMarker["phase"] })} />
    </InspectorRow>
    {event.phase === "at" && <InspectorRow label={`At ${Math.round((event.fraction ?? 0.5) * 100)}% of the way here`} stack>
      <input type="range" min={0} max={100} aria-label="command position" value={Math.round((event.fraction ?? 0.5) * 100)}
        onChange={(e) => update({ fraction: Number(e.target.value) / 100 })}
        style={{ width: "100%", accentColor: "var(--tempo-purple)" }} />
    </InspectorRow>}
    <div><Button size="sm" onClick={() => { store.saveProject(); navigate({ view: "commands" }); }}>Manage commands</Button></div>
  </>;
}

function Rotation({ id }: { id: string }) {
  const target = useEditorStore((s) => s.rotTargets.find((r) => r.id === id));
  const ordinal = useEditorStore((s) => s.rotTargets.filter(isHeadingMarker).findIndex((r) => r.id === id) + 1);
  const store = useEditorStore.getState();
  if (!target) return null;
  if (target.kind === "lock" || target.kind === "key") return <LockMarker marker={target} />;
  if (!isHeadingMarker(target)) return null;
  return <>
    <LegSelect ariaLabel="rotation target waypoint" value={target.segment}
      onChange={(next) => store.updateRotTarget(target.id, { segment: next })} />
    <RotationTargetRow target={target} ordinal={ordinal} selected
      onUpdate={(patch) => store.updateRotTarget(target.id, patch)}
      onKind={(kind) => store.setRotTargetKind(target.id, kind)} />
  </>;
}

function LockMarker({ marker }: { marker: Extract<RotTarget, { kind: "lock" | "key" }> }) {
  const store = useEditorStore.getState();
  return <div data-testid={`lock-row-${marker.id}`} className="rotation-target rotation-target--editor" data-lock-kind={marker.kind}
    data-selected aria-label={marker.kind === "lock" ? "Rotation Lock" : "Rotation Key"}>
    <InspectorRow label="Marker">
      <SegmentedControl size="sm" ariaLabel="marker kind" value={marker.kind}
        onChange={(v) => store.updateRotTarget(marker.id, { kind: v as "lock" | "key" })}
        options={[{ value: "lock", label: "Lock" }, { value: "key", label: "Key" }]} />
    </InspectorRow>
    <LegSelect ariaLabel="rotation lock waypoint" value={marker.segment}
      onChange={(next) => store.updateRotTarget(marker.id, { segment: next })} />
    <InspectorRow label="Position (%)">
      <OptionalNumberField value={Math.round(marker.at * 100)} ariaLabel="rotation lock position" si="%" min={0} max={100} width={64}
        onChange={(value) => { if (value != null) store.updateRotTarget(marker.id, { at: Math.max(0, Math.min(1, value / 100)) }); }} />
    </InspectorRow>
  </div>;
}
