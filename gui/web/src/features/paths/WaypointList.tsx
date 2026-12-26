// the path's outline: the start point, then one row per waypoint. Selection,
// hover and reorder all go through the store, so the canvas, inspector and
// footer follow. Inside an auto the rows are the
// drive's waypoints, each with the count of the auto's own commands there, and
// the stretches between them carry no rows of their own.
import { Fragment, useCallback, useEffect, useMemo, useRef, useState, type KeyboardEvent, type PointerEvent } from "react";
import { useEditorStore, type Waypoint } from "./pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { OutlineRow } from "../../components/outline/OutlineRow";
import { AddButton, EmptyState } from "../../components/outline/AddButton";
import { IconButton } from "../../components/IconButton";
import { RemoveButton } from "../../components/RemoveButton";
import { fmtXY, waypointLabel } from "./pathFormat";
import { usePoseStore } from "../poses/poseStore";
import { Icon } from "../../components/Icon";
import { allDefault, commandIn, keyLabel, moveKeysText, useKeybindStore, withKey, type Overrides } from "../keybinds/keybindStore";
import { useAutoWaypoints } from "./AutoWaypointContext";
import { routeFieldBounds } from "./fieldBounds";
import { fieldBounds } from "../../canvas/view/transform";
import { useSteadyWaypoints } from "./useSteadyWaypoints";
import { legBarsFor } from "./legBars";
import { fmtSeconds } from "../autos/labels";

type DropTarget = { row: number; position: "before" | "after"; to: number };
type GripDrag = {
  from: number;
  pointerId: number;
  startX: number;
  startY: number;
  x: number;
  y: number;
  handle: HTMLButtonElement;
  scrollElement: HTMLElement | null;
  scrollFrame: number;
  waypoints: Waypoint[];
  active: boolean;
  target: DropTarget | null;
};

/** move a waypoint to another index as one undo step. The store only swaps
 *  neighbours, so a drag walks it there inside a gesture. */
export function moveWaypointTo(from: number, to: number): void {
  const st = useEditorStore.getState();
  const n = st.waypoints.length;
  if (!Number.isInteger(from) || !Number.isInteger(to) || from === to || from < 0 || to < 0 || from >= n || to >= n) return;
  st.beginGesture();
  let cur = from;
  while (cur !== to) {
    const dir: -1 | 1 = cur < to ? 1 : -1;
    useEditorStore.getState().reorderWaypoint(cur, dir);
    cur += dir;
  }
  st.endGesture();
}

/**
 * add a waypoint after the selected one, or after the last with none selected.
 * Between two waypoints it lands halfway along the leg it splits and takes the
 * next number; at the end it lands one metre on along the last leg's direction.
 * Either way the new waypoint is selected.
 */
export function addWaypointAfterSelection(): void {
  const st = useEditorStore.getState();
  const n = st.waypoints.length;
  if (n === 0) return;
  const after = st.selected;
  if (after != null && after >= 0 && after < n - 1) {
    const from = st.waypoints[after], to = st.waypoints[after + 1];
    st.insertWaypoint(after, (from.x + to.x) / 2, (from.y + to.y) / 2);
    return;
  }
  const last = st.waypoints[n - 1];
  const prev = st.waypoints[n - 2];
  let dx = 1, dy = 0;
  if (prev) {
    const len = Math.hypot(last.x - prev.x, last.y - prev.y);
    if (len > 1e-6) { dx = (last.x - prev.x) / len; dy = (last.y - prev.y) / len; }
  }
  const { lengthM, widthM, origin } = routeFieldBounds(st);
  const b = fieldBounds(lengthM, widthM, origin);
  const clamp = (v: number, lo: number, hi: number) => Math.min(hi - 0.3, Math.max(lo + 0.3, v));
  st.addWaypoint(clamp(last.x + dx, b.minX, b.maxX), clamp(last.y + dy, b.minY, b.maxY));
  st.select(n);
}

const LIST_MOVES: Record<string, { key: string; extend: boolean }> = {
  "pathList.next": { key: "ArrowDown", extend: false }, "pathList.previous": { key: "ArrowUp", extend: false },
  "pathList.first": { key: "Home", extend: false }, "pathList.last": { key: "End", extend: false },
  "pathList.extendNext": { key: "ArrowDown", extend: true }, "pathList.extendPrevious": { key: "ArrowUp", extend: true },
  "pathList.extendFirst": { key: "Home", extend: true }, "pathList.extendLast": { key: "End", extend: true },
};

/** the list move a waypoint row command makes: the key `arrowTarget` takes, and whether it extends the selection. */
export function listMove(command: string | null): { key: string; extend: boolean } | null {
  return command ? LIST_MOVES[command] ?? null : null;
}

/** the row an arrow key lands on from `current`, or null for a key the list ignores. */
export function arrowTarget(key: string, current: number, count: number): number | null {
  if (count === 0) return null;
  switch (key) {
    case "ArrowDown": return Math.min(count - 1, current + 1);
    case "ArrowUp": return Math.max(0, current - 1);
    case "Home": return 0;
    case "End": return count - 1;
    default: return null;
  }
}

/**
 * what an empty list's "?" says to do. On the Paths page (`panel`) the field
 * has tools: the Waypoint tool keeps placing through the start and the first
 * waypoint and then returns to Select, so the hint names the tool's key, as
 * bound, and the panel's add button for the waypoints after those. A path
 * edited inside an auto has no tools, and every click on its field adds.
 */
export function emptyListHint(panel: boolean, overrides: Overrides): string {
  if (!panel) return "Click the field to drop the start point, then again for each waypoint.";
  const key = keyLabel("paths.toolWaypoint", overrides);
  return `Click the field with the Waypoint tool to place the start, then the first waypoint. The tool then returns to Select. ${
    key ? `Press ${key} or + Waypoint` : "Pick it again or press + Waypoint"} to add more.`;
}

/**
 * the waypoints in route order. In the path panel (`panel`) each row shows
 * its badge, name, position and planned arrival time, and adding lives in the
 * panel.
 */
export function WaypointList({ issues = [], panel = false }: { issues?: readonly { waypoint?: number }[]; panel?: boolean } = {}) {
  const inAuto = useAutoWaypoints();
  const waypoints = useSteadyWaypoints();
  const selected = useEditorStore((s) => s.selected);
  const multi = useEditorStore((s) => s.multi);
  const hover = useEditorStore((s) => s.hover);
  const units = useSettingsStore((s) => s.units);
  const poses = usePoseStore((s) => s.poses);
  const plan = useEditorStore((s) => panel ? s.plan : null);
  const arrivals = useMemo(() => plan && plan.count > 1 ? [0, ...legBarsFor(plan, waypoints).map((bar) => bar.endS)] : null, [plan, waypoints]);
  const listRef = useRef<HTMLDivElement>(null);
  const gripDrag = useRef<GripDrag | null>(null);
  const keyboardFocus = useRef<number | null>(null);
  const [dragState, setDragState] = useState<{ from: number; target: DropTarget | null } | null>(null);
  const store = useEditorStore.getState();
  // one row stays in the tab order: the selected one, else the start.
  const activeRow = selected != null && waypoints[selected] ? selected : 0;

  // the out-of-the-box keys keep the tooltips' own wording.
  const keybinds = useKeybindStore((state) => state.overrides);
  const removeTitle = allDefault(["paths.delete"], keybinds) ? "Remove (⌫)" : withKey("Remove", "paths.delete", keybinds);
  const moves = moveKeysText("pathList.moveUp", "pathList.moveDown", keybinds);
  const gripTitle = allDefault(["pathList.moveUp", "pathList.moveDown"], keybinds)
    ? "Drag to reorder. Up and down arrow keys move this row. Escape cancels a drag."
    : `Drag to reorder.${moves ? ` With this grip focused, ${moves}.` : ""} Escape cancels a drag.`;
  const cancelDrag = useCallback(() => {
    const drag = gripDrag.current;
    gripDrag.current = null;
    setDragState(null);
    if (drag?.scrollFrame) cancelAnimationFrame(drag.scrollFrame);
    if (drag?.handle.hasPointerCapture?.(drag.pointerId)) drag.handle.releasePointerCapture(drag.pointerId);
  }, []);

  useEffect(() => {
    const onKey = (event: globalThis.KeyboardEvent) => {
      if (event.key !== "Escape" || gripDrag.current == null) return;
      event.preventDefault();
      event.stopPropagation();
      cancelDrag();
    };
    window.addEventListener("keydown", onKey, true);
    window.addEventListener("blur", cancelDrag);
    return () => {
      window.removeEventListener("keydown", onKey, true);
      window.removeEventListener("blur", cancelDrag);
      const drag = gripDrag.current;
      gripDrag.current = null;
      if (drag?.scrollFrame) cancelAnimationFrame(drag.scrollFrame);
      if (drag?.handle.hasPointerCapture?.(drag.pointerId)) drag.handle.releasePointerCapture(drag.pointerId);
    };
  }, [cancelDrag]);

  useEffect(() => {
    if (gripDrag.current != null && gripDrag.current.waypoints !== waypoints) cancelDrag();
    if (keyboardFocus.current != null) {
      const handle = listRef.current?.querySelector<HTMLButtonElement>(`[data-waypoint-row="${keyboardFocus.current}"] .orow__handle`);
      handle?.focus({ preventScroll: true });
      handle?.scrollIntoView?.({ block: "nearest" });
      keyboardFocus.current = null;
    }
  }, [waypoints, cancelDrag]);

  const startDrag = (event: PointerEvent<HTMLButtonElement>, from: number) => {
    if (event.button !== 0 || !event.isPrimary || gripDrag.current != null) return;
    event.preventDefault();
    event.stopPropagation();
    event.currentTarget.focus({ preventScroll: true });
    let scrollElement = listRef.current?.parentElement ?? null;
    while (scrollElement != null && !/(auto|scroll)/.test(getComputedStyle(scrollElement).overflowY)) scrollElement = scrollElement.parentElement;
    gripDrag.current = {
      from, pointerId: event.pointerId, startX: event.clientX, startY: event.clientY,
      x: event.clientX, y: event.clientY, handle: event.currentTarget, scrollElement, scrollFrame: 0,
      waypoints, active: false, target: null,
    };
    event.currentTarget.setPointerCapture?.(event.pointerId);
  };

  const updateTarget = (drag: GripDrag) => {
    const list = listRef.current;
    if (list == null) return;
    const bounds = list.getBoundingClientRect();
    const viewport = drag.scrollElement?.getBoundingClientRect() ?? bounds;
    let target: DropTarget | null = null;
    if (drag.x >= Math.max(bounds.left, viewport.left) && drag.x <= Math.min(bounds.right, viewport.right)
      && drag.y >= Math.max(bounds.top, viewport.top) && drag.y <= Math.min(bounds.bottom, viewport.bottom)) {
      const rows = [...list.querySelectorAll<HTMLElement>("[data-waypoint-row]")];
      const before = rows.findIndex((row) => {
        const rect = row.getBoundingClientRect();
        return drag.y < rect.top + rect.height / 2;
      });
      const row = before < 0 ? rows.length - 1 : before;
      const insertion = before < 0 ? rows.length : before;
      const to = insertion - (drag.from < insertion ? 1 : 0);
      if (to !== drag.from) target = { row, position: before < 0 ? "after" : "before", to };
    }
    drag.target = target;
    setDragState({ from: drag.from, target });
  };

  const scrollDrag = (drag: GripDrag) => {
    const element = drag.scrollElement;
    if (element == null || drag.scrollFrame || element.scrollHeight <= element.clientHeight) return;
    const tick = () => {
      drag.scrollFrame = 0;
      if (gripDrag.current !== drag) return;
      const bounds = element.getBoundingClientRect();
      if (drag.x < bounds.left || drag.x > bounds.right || drag.y < bounds.top || drag.y > bounds.bottom) return;
      const delta = drag.y < bounds.top + 32 ? -10 : drag.y > bounds.bottom - 32 ? 10 : 0;
      const next = Math.max(0, Math.min(element.scrollHeight - element.clientHeight, element.scrollTop + delta));
      if (next === element.scrollTop) return;
      element.scrollTop = next;
      updateTarget(drag);
      drag.scrollFrame = requestAnimationFrame(tick);
    };
    drag.scrollFrame = requestAnimationFrame(tick);
  };

  const updateDrag = (event: PointerEvent) => {
    const drag = gripDrag.current;
    if (drag == null || event.pointerId !== drag.pointerId) return;
    if (useEditorStore.getState().waypoints !== drag.waypoints) { cancelDrag(); return; }
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (!drag.active && Math.hypot(drag.x - drag.startX, drag.y - drag.startY) < 5) return;
    drag.active = true;
    event.preventDefault();
    updateTarget(drag);
    scrollDrag(drag);
  };

  const finishDrag = (event: PointerEvent) => {
    if (event.pointerId !== gripDrag.current?.pointerId) return;
    updateDrag(event);
    const drag = gripDrag.current;
    cancelDrag();
    if (drag?.active && drag.target != null) moveWaypointTo(drag.from, drag.target.to);
  };

  const moveWithKeyboard = (event: KeyboardEvent<HTMLButtonElement>, from: number) => {
    const command = commandIn(event.nativeEvent, "pathGrip");
    if (!command) return;
    event.preventDefault();
    event.stopPropagation();
    const to = from + (command === "pathList.moveUp" ? -1 : 1);
    if (to < 0 || to >= waypoints.length || gripDrag.current != null) return;
    keyboardFocus.current = to;
    moveWaypointTo(from, to);
  };

  const pick = (i: number, shift: boolean) => {
    if (shift) store.toggleMulti(i);
    else { store.select(i); store.selectZone(null); store.selectHook(null); }
    store.selectRot(null);
  };

  // the list keys on a focused row walk the list; selection follows focus, and
  // the extending keys add to the multi-selection the way a shift-click does.
  // A key the list takes goes no further, so the page does not also act on it.
  const walk = (event: KeyboardEvent<HTMLDivElement>) => {
    if (!(event.target instanceof HTMLElement) || event.target.getAttribute("role") !== "option") return;
    const current = Number(event.target.closest<HTMLElement>("[data-waypoint-row]")?.dataset.waypointRow);
    const move = listMove(commandIn(event.nativeEvent, "pathRows"));
    const next = Number.isInteger(current) && move ? arrowTarget(move.key, current, waypoints.length) : null;
    if (next == null) return;
    event.preventDefault();
    event.stopPropagation();
    if (next === current) return;
    pick(next, move!.extend);
    listRef.current?.querySelector<HTMLElement>(`[data-waypoint-row="${next}"] .orow`)?.focus();
  };
  const issueRows = new Set(issues.map((x) => x.waypoint).filter((x): x is number => x != null));

  return (
    <div ref={listRef} role="listbox" aria-label="Waypoints" aria-multiselectable="true" data-testid="waypoint-list"
      className={panel ? "waypoint-list waypoint-list--panel" : "waypoint-list"}
      onPointerMove={updateDrag} onPointerUp={finishDrag} onKeyDown={walk}
      onPointerCancel={(event) => { if (event.pointerId === gripDrag.current?.pointerId) cancelDrag(); }}
      onLostPointerCapture={(event) => { if (event.pointerId === gripDrag.current?.pointerId) cancelDrag(); }}
      onClick={(e) => { if (e.target === e.currentTarget) { store.select(null); store.selectRot(null); } }}>
      {waypoints.length === 0 ? (
        <EmptyState title="No waypoints yet" hint={emptyListHint(panel, keybinds)} />
      ) : waypoints.map((w, i) => {
        const on = i === selected || multi.includes(i);
        const active = i === activeRow;
        const label = waypointLabel(i);
        const commandCount = inAuto?.commandsAt(i) ?? 0;
        const pose = w.poseId ? poses[w.poseId] : undefined;
        const place = fmtXY(w.x, w.y, units);
        const arrival = arrivals?.[i];
        return (
          <Fragment key={w.id ?? i}>
            <div data-waypoint-row={i} title={place}>
              <OutlineRow index={panel && i === 0 ? "S" : i}
                label={panel ? pose?.name ?? label : <>{label}{pose && <small className="waypoint-link-name">{pose.name}</small>}</>}
                sub={panel ? place.replace(/[()]/g, "") : place}
                selected={on} hot={hover?.kind === "wp" && hover.index === i} issue={issueRows.has(i)}
                tabIndex={active ? 0 : -1}
                onSelect={({ shift }) => pick(i, shift)}
                onHover={(over) => store.setHover(over ? { kind: "wp", index: i } : null)}
                reorder={{
                  onPointerDown: (event) => startDrag(event, i), onKeyDown: (event) => moveWithKeyboard(event, i),
                  title: gripTitle,
                  dragging: dragState?.from === i,
                  dropPosition: dragState?.target?.row === i ? dragState.target.position : undefined,
                }} testid={`wp-row-${i}`} ariaLabel={label}
                meta={panel ? arrival != null ? <span className="waypoint-list__arrival">{fmtSeconds(arrival)}</span> : undefined
                  : commandCount > 0 ? <span className="waypoint-commands" role="img"
                  title={`${commandCount} command${commandCount === 1 ? "" : "s"} in this auto`}
                  aria-label={`${commandCount} command${commandCount === 1 ? "" : "s"} in this auto`}>
                  <Icon name="command" size={12} /><span aria-hidden="true">{commandCount}</span>
                </span> : undefined}
                actions={panel
                  ? <RemoveButton label={`Remove ${label}`} title={removeTitle} tabIndex={active ? undefined : -1}
                    onClick={() => store.deleteWaypoint(i)} />
                  : <IconButton size="sm" variant="ghost" aria-label={`Remove ${label}`} title={removeTitle}
                    tabIndex={active ? undefined : -1} onClick={() => store.deleteWaypoint(i)}><Icon name="close" size={14} /></IconButton>} />
            </div>
          </Fragment>
        );
      })}
      {waypoints.length > 0 && !panel && (
        <AddButton onClick={addWaypointAfterSelection}
          title={selected != null && selected < waypoints.length - 1 ? "Add a waypoint after the selected one" : "Add a waypoint after the last"}>Add waypoint</AddButton>
      )}
    </div>
  );
}
