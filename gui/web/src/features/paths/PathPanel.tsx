// the Properties tab of the path panel: a head naming what it edits, then the
// path's own settings with nothing selected, the selected waypoint's, or the
// selected item's.
import { useLayoutEffect, useRef, useState } from "react";
import { useEditorStore, selectPathItem, selectionIndices } from "./pathEditorStore";
import { PathInspectorPanel } from "./PathInspectorPanel";
import { PathProperties } from "./PathProperties";
import { PathItemPanel, usePathItemHead } from "./PathItemPanel";
import { deletePathItem } from "./pathItems";
import type { PathIssue } from "./pathIssues";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { waypointLabel } from "./pathFormat";
import { usePoseStore } from "../poses/poseStore";
import { planDistance } from "../../canvas/path/trajectory";
import { useMeasurements } from "../../units/useMeasurements";
import { MAX_SETLIST_STRING_LENGTH } from "../autos/tree";
import "./pathPanel.css";

export function PathPanel({ issues, onShowCode }: { issues: readonly PathIssue[]; onShowCode: () => void }) {
  const selected = useEditorStore((s) => s.selected != null && s.waypoints[s.selected] != null ? s.selected : null);
  const item = useEditorStore(selectPathItem);
  const head = usePathItemHead(item);
  if (item && head) return <>
    <PanelHead kind={head.kind} name={head.name} onRemove={() => deletePathItem(item)} />
    <PathItemPanel item={item} />
  </>;
  if (selected != null) return <>
    <WaypointHead index={selected} />
    <PathInspectorPanel issues={issues} />
  </>;
  return <>
    <PathHead />
    <PathProperties issues={issues} onShowCode={onShowCode} />
  </>;
}

/** the path's head: its name, which a click renames, and the length of its plan. */
function PathHead() {
  const name = useEditorStore((s) => s.pathName);
  const codeInvalid = useEditorStore((s) => s.codeInvalid);
  const length = useEditorStore((s) => s.plan && s.plan.count > 1 ? planDistance(s.plan) : null);
  const measure = useMeasurements();
  return <div className="path-panel__head path-panel__head--plain">
    <div className="path-panel__title">
      <span className="path-panel__kind">Path</span>
      <RenameField name={name || "Path"} disabled={codeInvalid} ariaLabel="Path name" maxLength={MAX_SETLIST_STRING_LENGTH}
        onRename={(next) => useEditorStore.getState().setPathName(next)} />
    </div>
    <span className="path-panel__length" data-testid="path-length" title="Length of the planned path">
      {length != null ? measure.format(length, "m", 2) : ""}</span>
  </div>;
}

/**
 * a heading that turns into a text field on click. Enter or leaving the field
 * saves a changed, non-blank name; Escape keeps the old one.
 */
export function RenameField({ name, onRename, disabled = false, ariaLabel, maxLength }: {
  name: string; onRename: (name: string) => void; disabled?: boolean; ariaLabel: string; maxLength?: number;
}) {
  const [draft, setDraft] = useState<string | null>(null);
  const button = useRef<HTMLButtonElement>(null);
  const finish = (save: boolean) => {
    if (draft == null) return;
    const next = draft.trim();
    setDraft(null);
    if (save && next && next !== name) onRename(next);
    requestAnimationFrame(() => button.current?.focus());
  };
  if (draft != null) return <input className="path-panel__name path-panel__name-input" aria-label={ariaLabel} autoFocus
    maxLength={maxLength} value={draft} onFocus={(event) => event.currentTarget.select()}
    onChange={(event) => setDraft(event.target.value)} onBlur={() => finish(true)}
    onKeyDown={(event) => {
      if (event.key !== "Enter" && event.key !== "Escape") return;
      event.preventDefault(); event.stopPropagation();
      finish(event.key === "Enter");
    }} />;
  return <h2 className="path-panel__name">
    <button ref={button} type="button" className="path-panel__rename" disabled={disabled} title={disabled ? undefined : "Rename"}
      aria-label={`${ariaLabel}: ${name}. Rename`} onClick={() => setDraft(name)}>{name}</button>
  </h2>;
}

/** the selected waypoint's head: step through the waypoints, then its kind and name, mirror, remove and deselect. */
function WaypointHead({ index }: { index: number }) {
  const count = useEditorStore((s) => s.waypoints.length);
  const poseId = useEditorStore((s) => s.waypoints[index]?.poseId);
  const poseName = usePoseStore((s) => poseId ? s.poses[poseId]?.name : undefined);
  const multi = useEditorStore((s) => s.multi);
  const selection = selectionIndices({ selected: index, multi });
  const mirrorLabel = selection.length > 1 ? "Mirror selected waypoints left/right" : "Mirror waypoint left/right";
  const step = (by: number) => useEditorStore.getState().select((index + by + count) % count);
  const label = waypointLabel(index);
  // the list row that selected this waypoint is gone; focus lands on the head, where Up and Down
  // keep walking the waypoints as they did in the list.
  const head = useRef<HTMLDivElement>(null);
  useLayoutEffect(() => {
    const active = document.activeElement;
    if (!active || active === document.body) head.current?.focus({ preventScroll: true });
  }, [index]);
  return <div ref={head} className="path-panel__head" data-waypoint-head={index} tabIndex={-1}
    role="group" aria-label={`${label} selected`}
    onKeyDown={(event) => {
      if (event.target !== event.currentTarget || (event.key !== "ArrowUp" && event.key !== "ArrowDown")) return;
      event.preventDefault(); event.stopPropagation();
      step(event.key === "ArrowUp" ? -1 : 1);
    }}>
    <IconButton aria-label="Previous waypoint" title="Previous waypoint" disabled={count < 2} onClick={() => step(-1)}><Icon name="chevron-left" /></IconButton>
    <IconButton aria-label="Next waypoint" title="Next waypoint" disabled={count < 2} onClick={() => step(1)}><Icon name="chevron-right" /></IconButton>
    <div className="path-panel__title">
      <span className="path-panel__kind">{index === 0 ? "Start" : label}</span>
      <h2 className="path-panel__name">{poseName ?? label}</h2>
    </div>
    <IconButton aria-label={mirrorLabel} title={mirrorLabel}
      onClick={() => useEditorStore.getState().mirrorWaypoints(selection)}><Icon name="mirror-field" /></IconButton>
    <IconButton aria-label="Remove waypoint" title="Remove (⌫)" disabled={count < 2 && index === 0}
      onClick={() => useEditorStore.getState().deleteWaypoint(index)}><Icon name="trash" /></IconButton>
    <DeselectButton />
  </div>;
}

export function PanelHead({ kind, name, deselect = true, onRemove }: { kind: string; name: string; deselect?: boolean; onRemove?: () => void }) {
  return <div className="path-panel__head path-panel__head--plain">
    <div className="path-panel__title">
      <span className="path-panel__kind">{kind}</span>
      <h2 className="path-panel__name">{name}</h2>
    </div>
    {onRemove && <IconButton aria-label={`Remove ${kind.toLowerCase()}`} title="Remove" onClick={onRemove}><Icon name="trash" /></IconButton>}
    {deselect && <DeselectButton />}
  </div>;
}

function DeselectButton() {
  return <IconButton aria-label="Deselect" title="Deselect (Esc)" onClick={() => useEditorStore.getState().selectItem(null)}><Icon name="close" /></IconButton>;
}
