// the step canvas in the Steps section: every step a node on a free canvas,
// curved connectors joining them in the order the auto runs them, and each
// group a box around its members (stepCanvasLayout.ts). The canvas, the step bar
// and the field light the same step on hover and select the same step on a
// click; a click on empty canvas or on Start selects the auto.
//
// A node drags anywhere. Dropped on a connector it runs there, dropped in a
// group's box it joins the group, dropped outside the box of the group it is
// in it runs right after that group; each of these puts it in the flow at the
// step graph's place for it. Dropped anywhere else it only moves.
// A group drags by its label with its members. A connector's add button adds
// a step where it runs. Dragging the empty canvas pans it.
//
// Nodes keep one stop in the tab order. Up and Down walk the steps in
// reading order and select as they go, Home and End jump to the ends, Left
// goes to a step's group or Check and Right into it, Alt with Up or Down
// moves the focused step within its group, Ctrl+D duplicates it, and Enter or
// F2 moves focus into its settings.
import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState, type CSSProperties, type KeyboardEvent, type PointerEvent } from "react";
import { flushSync } from "react-dom";
import { useAutoEditorStore } from "./autoEditorStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { useGroupLabel, fmtSeconds } from "./labels";
import { useNames } from "../../vocabulary/names";
import { codeOnlyOf, findNode, findParent, sideSteps, type CheckLane, type GroupNode, type SetlistNode } from "./tree";
import type { GraphNode } from "./stepGraph";
import { distanceTo, draggedKeys, layoutStepCanvas, type CanvasEdge, type Point, type StepLayout } from "./stepCanvasLayout";
import { slotOf, type StepSlot } from "./stepSlots";
import { useCheckLabel, useStepStyles } from "./stepDescribe";
import { useAutoSchedule } from "./useAutoSchedule";
import { stepSeconds, useStepName } from "./stepNames";
import { AddStepMenu } from "./AddStepMenu";
import { commandIn } from "../keybinds/keybindStore";
import { Icon } from "../../components/Icon";
import "./stepsSection.css";

const NO_BRANCHES: Readonly<Record<string, CheckLane>> = {};
/** the margin around the steps inside the canvas, CSS px. */
const PAD = 24;
/** a press that moves less than this is a click, CSS px. */
const DRAG_PX = 4;
/** how near a connector a dragged step drops onto it, canvas px. */
const DROP_PX = 14;
/** offsets snap to this grid, the canvas's dot spacing halved. */
const SNAP = 8;

/** the open auto's previewed side of each Check. */
export function useBranches(): (checkId: string) => CheckLane {
  const branches = useAutoEditorStore((s) => s.branchPreview ?? NO_BRANCHES);
  return useCallback((checkId: string) => branches[checkId] ?? "yes", [branches]);
}

/** the step canvas node of step `id`, when the canvas shows it. */
export function graphNode(id: string): HTMLElement | null {
  return [...document.querySelectorAll<HTMLElement>("[data-step-graph] [data-step-id]")].find((item) => item.dataset.stepId === id) ?? null;
}

/** where a dragged step lands: on a connector, in a group, out of its group, or just elsewhere on the canvas. */
type DropTarget =
  | { kind: "slot"; slot: StepSlot; edge?: string; box?: string }
  | { kind: "place" };

interface Drag {
  id: string;
  keys: ReadonlySet<string>;
  pointer: number;
  from: Point;
  dx: number;
  dy: number;
  moved: boolean;
  target: DropTarget;
}

const snap = (value: number) => Math.round(value / SNAP) * SNAP;

/**
 * the step graph on its dotted surface. `onContentHeight` hears the height the
 * laid-out steps take with their padding, CSS px, whenever it changes.
 */
export function StepCanvas({ fit, onAdd, onContentHeight }: { fit: boolean; onAdd: () => void; onContentHeight?: (height: number) => void }) {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const stored = useAutoEditorStore((s) => s.auto?.stepLayout);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  const hoverId = useAutoEditorStore((s) => s.hoverNodeId);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const styles = useStepStyles();
  const schedule = useAutoSchedule()?.schedule;
  const branch = useBranches();
  const groupLabel = useGroupLabel();
  const vocab = useNames();
  const stepName = useStepName();
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const libraryCommands = useMemo(() => Object.values(buildNamedCommandLookup(bindingCommands).byId), [bindingCommands]);
  // a check's node is named by what it tests, "If Has fuel", as its head reads it.
  const checkName = useCheckLabel();
  const scroller = useRef<HTMLDivElement>(null);
  const surface = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 0, h: 0 });
  const [cursor, setCursor] = useState<string | null>(null);
  const [drag, setDrag] = useState<Drag | null>(null);
  const dragRef = useRef<Drag | null>(null);
  const [hotEdge, setHotEdge] = useState<string | null>(null);
  const [adding, setAdding] = useState<{ edge: string; slot: StepSlot; place: string } | null>(null);
  const addOpener = useRef<HTMLButtonElement>(null);
  const pan = useRef<{ pointer: number; x: number; y: number; left: number; top: number; moved: boolean } | null>(null);
  const suppressClick = useRef(false);
  const options = useMemo(() => ({ branch, groupLabel: (node: GroupNode) => groupLabel(node.type) }), [branch, groupLabel]);
  // drops are found on the layout as it stands; what is drawn follows the dragged step, its connectors with it.
  const layout = useMemo(() => root ? layoutStepCanvas(root, options, stored) : null, [root, options, stored]);
  const drawn = useMemo(() => {
    if (!root || !layout || !drag?.moved) return layout;
    const moved: Record<string, { x: number; y: number }> = { ...stored };
    for (const key of drag.keys) {
      const own = moved[key] ?? { x: 0, y: 0 };
      moved[key] = { x: own.x + drag.dx, y: own.y + drag.dy };
    }
    return layoutStepCanvas(root, options, moved, drag.keys);
  }, [root, layout, options, stored, drag]);
  // the reading order the keys walk, and the group or Check each step sits in.
  const { order, parent } = useMemo(() => {
    const order: string[] = [];
    const parent = new Map<string, string>();
    const visit = (node: SetlistNode, owner: string | null) => {
      order.push(node.id);
      if (owner) parent.set(node.id, owner);
      if (node.kind === "group") node.children.forEach((child) => visit(child, node.id));
      if (node.kind === "check") [...sideSteps(node.yes), ...sideSteps(node.no)].forEach((child) => visit(child, node.id));
    };
    if (root?.kind === "group") root.children.forEach((child) => visit(child, null));
    return { order, parent };
  }, [root]);

  // the laid-out steps, not a step being dragged, so the section holds still under a drag.
  const contentHeight = layout ? layout.bounds.h + PAD * 2 : null;
  useLayoutEffect(() => {
    if (contentHeight != null) onContentHeight?.(contentHeight);
  }, [contentHeight, onContentHeight]);

  useEffect(() => {
    const element = scroller.current;
    if (!element || typeof ResizeObserver === "undefined") return;
    const observer = new ResizeObserver(() => setSize({ w: element.clientWidth, h: element.clientHeight }));
    observer.observe(element);
    setSize({ w: element.clientWidth, h: element.clientHeight });
    return () => observer.disconnect();
  }, []);

  // a step selected from the field, the bar or the code scrolls into view on the canvas.
  useLayoutEffect(() => {
    if (!selectedId || fit) return;
    graphNode(selectedId)?.scrollIntoView?.({ block: "nearest", inline: "nearest" });
  }, [selectedId, fit]);

  // a step removed while its node had focus hands focus to the step that takes its place,
  // else the one before it, else Add step.
  const lastOrder = useRef<{ order: string[]; focused: string | null }>({ order: [], focused: null });
  useLayoutEffect(() => {
    const previous = lastOrder.current;
    lastOrder.current = { order, focused: previous.focused };
    const gone = previous.focused;
    const lost = document.activeElement == null || document.activeElement === document.body;
    if (!gone || order.includes(gone) || !lost) return;
    const at = previous.order.indexOf(gone);
    const next = previous.order.slice(at + 1).find((id) => order.includes(id)) ?? previous.order.slice(0, at).reverse().find((id) => order.includes(id));
    lastOrder.current.focused = next ?? null;
    if (next) { setCursor(next); graphNode(next)?.focus({ preventScroll: true }); }
    else document.querySelector<HTMLElement>('[data-testid="auto-steps"] button[aria-label="Add step"]')?.focus({ preventScroll: true });
  }, [order]);

  const closeAdd = useCallback((refocus: boolean) => {
    setAdding(null);
    if (refocus) document.querySelector<HTMLElement>('[data-testid="auto-steps"] button[aria-label="Add step"]')?.focus({ preventScroll: true });
  }, []);

  if (!root || !layout || !drawn) return null;
  const store = useAutoEditorStore.getState();
  const tabStop = selectedId && order.includes(selectedId) ? selectedId : cursor && order.includes(cursor) ? cursor : order[0] ?? null;
  const contentW = layout.bounds.w + PAD * 2, contentH = layout.bounds.h + PAD * 2;
  const scale = fit && size.w > 0 && size.h > 0 ? Math.min(1, (size.w - 8) / contentW, (size.h - 8) / contentH) : 1;
  const ox = layout.bounds.x - PAD, oy = layout.bounds.y - PAD;
  const select = (id: string | null) => { if (id) setCursor(id); store.selectNode(id); };
  const focusNode = (id: string) => graphNode(id)?.focus({ preventScroll: false });
  const at = (x: number, y: number): CSSProperties => ({ left: x - ox, top: y - oy });

  /** the canvas point under a pointer. */
  const toCanvas = (clientX: number, clientY: number): Point => {
    const rect = surface.current!.getBoundingClientRect();
    return { x: (clientX - rect.left) / scale + ox, y: (clientY - rect.top) / scale + oy };
  };

  /** where step `id`, dragged to `point`, would land. */
  const targetAt = (id: string, keys: ReadonlySet<string>, point: Point): DropTarget => {
    if (id === "start") return { kind: "place" };
    const touches = (edge: CanvasEdge) => edge.key.split(/[>:]/).some((part) => keys.has(part));
    let best: { edge: CanvasEdge; distance: number } | null = null;
    for (const edge of layout.edges) {
      if (!edge.slot || touches(edge)) continue;
      const distance = distanceTo(edge, point);
      if (distance <= DROP_PX / scale && (!best || distance < best.distance)) best = { edge, distance };
    }
    if (best) return { kind: "slot", slot: best.edge.slot!, edge: best.edge.key };
    const owner = findParent(root, id);
    // the innermost box under the pointer that is not the step's own or inside it.
    const box = [...layout.boxes].reverse().find((candidate) => !keys.has(candidate.id)
      && point.x >= candidate.x && point.x <= candidate.x + candidate.w && point.y >= candidate.y && point.y <= candidate.y + candidate.h);
    if (box && box.id !== owner?.id) return { kind: "slot", slot: { kind: "group", groupId: box.id, index: box.node.children.length }, box: box.id };
    if (box) return { kind: "place" };
    // out of the box of the group it is in: it runs right after that group.
    if (owner && owner.id !== root.id && owner.kind === "group" && layout.boxes.some((candidate) => candidate.id === owner.id)) {
      const after = slotOf(root, owner.id);
      if (after) return { kind: "slot", slot: { ...after, index: after.index + 1 }, box: findParent(root, owner.id)?.id };
    }
    return { kind: "place" };
  };

  const startDrag = (event: PointerEvent<HTMLElement>, id: string) => {
    suppressClick.current = false;
    if (event.button !== 0 || codeInvalid) return;
    event.stopPropagation();
    const next: Drag = { id, keys: new Set(draggedKeys(root, id)), pointer: event.pointerId, from: { x: event.clientX, y: event.clientY },
      dx: 0, dy: 0, moved: false, target: { kind: "place" } };
    dragRef.current = next;
  };
  const moveDrag = (event: PointerEvent<HTMLElement>) => {
    const current = dragRef.current;
    if (!current || current.pointer !== event.pointerId) return;
    const dx = (event.clientX - current.from.x) / scale, dy = (event.clientY - current.from.y) / scale;
    if (!current.moved && Math.hypot(dx, dy) * scale < DRAG_PX) return;
    if (!current.moved) (event.currentTarget as HTMLElement).setPointerCapture?.(event.pointerId);
    const next = { ...current, dx, dy, moved: true, target: targetAt(current.id, current.keys, toCanvas(event.clientX, event.clientY)) };
    dragRef.current = next;
    setDrag(next);
  };
  const endDrag = (event: PointerEvent<HTMLElement>, cancel = false) => {
    const current = dragRef.current;
    if (!current || current.pointer !== event.pointerId) return;
    dragRef.current = null;
    setDrag(null);
    if (!current.moved) return;
    suppressClick.current = true;
    if (cancel) return;
    const offsets: Record<string, { x: number; y: number }> = { ...stored };
    const slot = current.target.kind === "slot" ? current.target.slot : null;
    for (const key of current.keys) {
      const own = offsets[key] ?? { x: 0, y: 0 };
      if (slot) delete offsets[key];
      else offsets[key] = { x: snap(own.x + current.dx), y: snap(own.y + current.dy) };
    }
    const moved = store.moveStep(current.id, slot, offsets as StepLayout);
    if (moved && current.id !== "start") select(current.id);
  };

  const onBackgroundDown = (event: PointerEvent<HTMLDivElement>) => {
    suppressClick.current = false;
    if (event.button !== 0 && event.button !== 1) return;
    const element = scroller.current;
    if (!element) return;
    pan.current = { pointer: event.pointerId, x: event.clientX, y: event.clientY, left: element.scrollLeft, top: element.scrollTop, moved: false };
  };
  const onBackgroundMove = (event: PointerEvent<HTMLDivElement>) => {
    const current = pan.current, element = scroller.current;
    if (!current || current.pointer !== event.pointerId || !element) return;
    const dx = event.clientX - current.x, dy = event.clientY - current.y;
    if (!current.moved && Math.hypot(dx, dy) < DRAG_PX) return;
    if (!current.moved) { current.moved = true; event.currentTarget.setPointerCapture?.(event.pointerId); }
    element.scrollLeft = current.left - dx;
    element.scrollTop = current.top - dy;
  };
  const onBackgroundUp = (event: PointerEvent<HTMLDivElement>) => {
    const current = pan.current;
    if (!current || current.pointer !== event.pointerId) return;
    pan.current = null;
    if (current.moved) suppressClick.current = true;
  };
  /** a click that ends a drag or a pan selects nothing. */
  const clicked = (run: () => void) => {
    if (suppressClick.current) { suppressClick.current = false; return; }
    run();
  };

  const onKeyDown = (event: KeyboardEvent<HTMLElement>, id: string) => {
    const command = commandIn(event.nativeEvent, "stepRows");
    if (!command) return;
    event.preventDefault();
    event.stopPropagation();
    if (command === "stepList.moveUp" || command === "stepList.moveDown") {
      if (store.codeBlocked) return;
      if (store.move(id, command === "stepList.moveUp" ? -1 : 1)) requestAnimationFrame(() => focusNode(id));
      return;
    }
    if (command === "stepList.duplicate") {
      if (store.codeBlocked) return;
      let copy: string | null = null;
      flushSync(() => { copy = store.duplicateStep(id); });
      if (copy) focusNode(copy);
      return;
    }
    if (command === "stepList.edit") {
      // the panel takes focus into the step's first control once Properties shows it.
      setCursor(id);
      store.openNewStep(id);
      return;
    }
    if (command === "stepList.select") { select(id); return; }
    const index = order.indexOf(id);
    let next: string | undefined;
    switch (command) {
      case "stepList.next": next = order[index + 1]; break;
      case "stepList.previous": next = order[index - 1]; break;
      case "stepList.first": next = order[0]; break;
      case "stepList.last": next = order[order.length - 1]; break;
      case "stepList.into": next = order[index + 1] && parent.get(order[index + 1]) === id ? order[index + 1] : undefined; break;
      case "stepList.out": next = parent.get(id); break;
    }
    if (!next) return;
    flushSync(() => select(next!));
    focusNode(next);
  };

  const nodeLabel = (node: GraphNode) => {
    if (node.kind === "start") return "Start";
    if (node.kind === "empty") return "Empty";
    return stepName(node.node!);
  };
  const lastName = root.children.length > 0 ? stepName(root.children.at(-1)!) : null;
  const lifted = (key: string): CSSProperties | undefined => drag?.moved && drag.keys.has(key) ? { zIndex: 3 } : undefined;
  const target = drag?.target.kind === "slot" ? drag.target : null;
  const placeWords = (slot: StepSlot): string => {
    if (slot.kind === "lane") {
      const check = findNode(root as SetlistNode, slot.checkId);
      const side = check?.kind === "check" ? sideSteps(check[slot.lane]) : [];
      const before = side[slot.index - 1];
      return before ? `after ${stepName(before)}` : `at the start of the ${vocab(slot.lane === "yes" ? "check.yes" : "check.no")} side`;
    }
    const group = findNode(root as SetlistNode, slot.groupId);
    const before = group?.kind === "group" ? group.children[slot.index - 1] : undefined;
    return before ? `after ${stepName(before)}` : group?.id === root.id ? "at the start of the auto" : "at the start of the group";
  };
  const addOn = (edge: CanvasEdge) => {
    if (!edge.slot) return;
    setAdding({ edge: edge.key, slot: edge.slot, place: placeWords(edge.slot) });
  };
  const pick = (node: SetlistNode) => {
    if (!adding) return;
    const id = store.placeStep(node, adding.slot);
    if (id) store.openNewStep(id);
  };
  const shownEdge = adding?.edge ?? hotEdge;

  return (
    <div ref={scroller} className="auto-steps__scroller" data-fit={fit || undefined} data-dragging={drag?.moved || undefined}
      onPointerDown={onBackgroundDown} onPointerMove={onBackgroundMove} onPointerUp={onBackgroundUp} onPointerCancel={onBackgroundUp}>
      <div className="auto-graph" data-step-graph data-testid="step-graph" role="group" aria-label="Step graph" data-pinned={layout.pinned || undefined}
        style={{ width: Math.max(contentW * scale, size.w), height: Math.max(contentH * scale, size.h) }}
        onClick={(event) => { if (event.target === event.currentTarget) clicked(() => select(null)); }}>
        <div ref={surface} className="auto-graph__canvas" data-graph-canvas style={{ width: contentW, height: contentH, transform: `scale(${scale})` }}
          onClick={(event) => { if (event.target === event.currentTarget) clicked(() => select(null)); }}>
          {/* a group is its dashed frame, which a press on its empty space selects, and its label, the handle that names, selects and drags it. */}
          {drawn.boxes.map((box) => <div key={box.id} className="auto-graph__box" data-step-box={box.id}
            data-selected={selectedId === box.id || undefined} data-hot={hoverId === box.id || undefined}
            data-drop={target?.box === box.id || undefined}
            style={{ ...at(box.x, box.y), width: box.w, height: box.h, opacity: box.dimmed ? 0.4 : 1, ...lifted(box.id) }}
            onPointerDown={(event) => event.stopPropagation()}
            onClick={(event) => { event.stopPropagation(); clicked(() => select(box.id)); }}
            onMouseEnter={() => store.setHover(box.id)} onMouseLeave={() => store.setHover(null)}>
            <button type="button" className="auto-graph__box-label" data-step-id={box.id} data-testid={`step-${box.id}`}
              aria-pressed={selectedId === box.id} aria-label={`${box.label} group`} tabIndex={tabStop === box.id ? 0 : -1}
              onPointerDown={(event) => startDrag(event, box.id)} onPointerMove={moveDrag}
              onPointerUp={(event) => endDrag(event)} onPointerCancel={(event) => endDrag(event, true)}
              onClick={(event) => { event.stopPropagation(); clicked(() => select(box.id)); }}
              onKeyDown={(event) => onKeyDown(event, box.id)}
              onFocus={() => { setCursor(box.id); lastOrder.current.focused = box.id; store.setFocusedNode(box.id); }}
              onBlur={() => { if (lastOrder.current.focused === box.id) lastOrder.current.focused = null; if (useAutoEditorStore.getState().focusedNodeId === box.id) store.setFocusedNode(null); }}>
              <Icon name="grip" size={10} className="auto-graph__grip" />{box.label}</button>
          </div>)}
          <svg className="auto-graph__edges" width={contentW} height={contentH} aria-hidden="true">
            <g transform={`translate(${-ox} ${-oy})`}>
              {drawn.edges.map((edge) => <g key={edge.key}>
                <path d={edge.d} className="auto-graph__edge" opacity={edge.dimmed ? 0.4 : 1}
                  data-drop={target?.edge === edge.key || undefined} data-hot={shownEdge === edge.key || undefined} />
                {edge.slot && !codeInvalid && <path d={edge.d} className="auto-graph__edge-hit"
                  onMouseEnter={() => setHotEdge(edge.key)} onMouseLeave={() => setHotEdge((hot) => hot === edge.key ? null : hot)} />}
              </g>)}
              {drawn.labels.map((label, index) => <text key={index} x={label.x} y={label.y} opacity={label.dimmed ? 0.4 : 1}>
                {vocab(label.text === "yes" ? "check.yes" : "check.no")}</text>)}
            </g>
          </svg>
          {layout.edges.map((edge) => edge.slot && shownEdge === edge.key && !drag && !codeInvalid
            && <button key={edge.key} ref={adding?.edge === edge.key ? addOpener : undefined} type="button" className="auto-graph__insert"
              aria-label={`Add a step ${placeWords(edge.slot)}`} title={`Add a step ${placeWords(edge.slot)}`} tabIndex={-1}
              aria-expanded={adding?.edge === edge.key} style={at(edge.mid.x - 9, edge.mid.y - 9)}
              onPointerDown={(event) => event.stopPropagation()}
              onMouseEnter={() => setHotEdge(edge.key)} onMouseLeave={() => setHotEdge((hot) => hot === edge.key ? null : hot)}
              onClick={(event) => { event.stopPropagation(); addOn(edge); }}><Icon name="plus" size={10} /></button>)}
          {drawn.nodes.map((node) => {
            const step = node.node;
            const style = step ? styles?.byId.get(step.id) : undefined;
            const seconds = step && step.kind !== "check" ? stepSeconds(step, schedule) : null;
            const label = nodeLabel(node);
            const selected = node.kind === "start" ? selectedId == null : step != null && selectedId === step.id;
            const position = { ...at(node.x, node.y), width: node.w, height: node.h, opacity: node.dimmed ? 0.4 : 1, ...lifted(node.id) } as CSSProperties;
            if (node.kind === "start" || node.kind === "empty") {
              // an empty side or group selects what holds it.
              const owner = node.kind === "empty" ? node.id.slice(0, node.id.lastIndexOf(":")) : null;
              return <button key={node.id} type="button" className="auto-graph__node auto-graph__node--plain" data-kind={node.kind}
                aria-label={node.kind === "start" ? "Start: the auto's settings" : "Empty side"} aria-pressed={node.kind === "start" ? selected : undefined}
                style={position} tabIndex={-1}
                onPointerDown={node.kind === "start" ? (event) => startDrag(event, "start") : (event) => event.stopPropagation()}
                onPointerMove={moveDrag} onPointerUp={(event) => endDrag(event)} onPointerCancel={(event) => endDrag(event, true)}
                onClick={(event) => { event.stopPropagation(); clicked(() => select(owner)); }}>{label}</button>;
            }
            const id = step!.id;
            const codeOnly = !!codeOnlyOf(step!, libraryCommands);
            return <button key={node.id} type="button" className="auto-graph__node" data-step-id={id} data-testid={`step-${id}`}
              data-kind={step!.kind} aria-pressed={selected} data-hot={hoverId === id || undefined} data-code-only={codeOnly || undefined}
              data-dragged={drag?.keys.has(id) || undefined}
              aria-label={`${style?.number != null ? `Step ${style.number}: ` : ""}${step!.kind === "check" ? checkName(step!) : label}${codeOnly ? ", as code only" : ""}${seconds != null ? `, ${fmtSeconds(seconds)}` : ""}`}
              title={step!.kind === "check" ? checkName(step!) : codeOnly ? `As code only: Library doesn't have ${label} yet` : label}
              tabIndex={tabStop === id ? 0 : -1} style={position}
              onPointerDown={(event) => startDrag(event, id)} onPointerMove={moveDrag}
              onPointerUp={(event) => endDrag(event)} onPointerCancel={(event) => endDrag(event, true)}
              onClick={(event) => { event.stopPropagation(); clicked(() => select(id)); }}
              onKeyDown={(event) => onKeyDown(event, id)}
              onFocus={() => { setCursor(id); lastOrder.current.focused = id; store.setFocusedNode(id); }}
              onBlur={() => { if (lastOrder.current.focused === id) lastOrder.current.focused = null; if (useAutoEditorStore.getState().focusedNodeId === id) store.setFocusedNode(null); }}
              onMouseEnter={() => store.setHover(id)} onMouseLeave={() => store.setHover(null)}>
              {style?.number != null && <span className="auto-graph__num">{style.number}</span>}
              {(step!.kind === "composer" || step!.kind === "to") && <span className="auto-graph__swatch" style={{ background: style?.color }} />}
              {step!.kind === "check" && <Icon name="check-step" size={12} className="auto-graph__diamond" />}
              <span className="auto-graph__label">{label}</span>
              <span className="auto-graph__time">{seconds != null ? fmtSeconds(seconds) : ""}</span>
            </button>;
          })}
          <button type="button" className="auto-graph__add" aria-label={lastName ? `Add step after ${lastName}` : "Add a step"}
            title="Add step" disabled={codeInvalid} data-drop={target && !target.edge && !target.box && target.slot.kind === "group"
              && target.slot.groupId === root.id && target.slot.index === root.children.length || undefined}
            style={{ ...at(drawn.end.x, drawn.end.y), width: drawn.end.w, height: drawn.end.h }}
            onPointerDown={(event) => event.stopPropagation()}
            onClick={(event) => {
              event.stopPropagation();
              // the menu adds at the end of the auto from here.
              useAutoEditorStore.getState().selectNode(null);
              onAdd();
            }}><Icon name="plus" size={12} /></button>
        </div>
      </div>
      {/* after the add buttons, so the one it opens from has its place when the menu measures it. */}
      {adding && !codeInvalid && <AddStepMenu place={adding.place} opener={addOpener} onClose={closeAdd} onPick={pick} />}
    </div>
  );
}
