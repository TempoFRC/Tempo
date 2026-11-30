import { readPreference, writePreference, removePreference } from "../../workspace/preferences";
import { useCallback, useEffect, useId, useMemo, useRef, useState, type RefObject } from "react";
import "./resizeDivider.css";

const storageKey = (key: string) => `tempo-panel-width:${key}`;

function readWidth(key: string): number | undefined {
  try {
    const stored = readPreference(storageKey(key));
    const width = stored == null ? NaN : Number(stored);
    return Number.isFinite(width) && width >= 64 && width <= 4096 ? width : undefined;
  } catch { return undefined; }
}

/** panel sizes are view preferences; pointer moves remain local until the drag ends. */
export function usePanelWidth(key: string) {
  const saved = useMemo(() => readWidth(key), [key]);
  const [draft, setDraft] = useState<{ key: string; width: number | undefined }>({ key, width: saved });
  const resize = useCallback((width: number | undefined) => setDraft({ key, width }), [key]);
  const commit = useCallback((width: number) => {
    if (!Number.isFinite(width) || width < 64 || width > 4096) return;
    const rounded = Math.round(width);
    setDraft({ key, width: rounded });
    try { writePreference(storageKey(key), String(rounded)); } catch { /* storage may be unavailable. */ }
  }, [key]);
  const reset = useCallback(() => {
    setDraft({ key, width: undefined });
    try { removePreference(storageKey(key)); } catch { /* storage may be unavailable. */ }
  }, [key]);
  return { width: draft.key === key ? draft.width : saved, resize, commit, reset };
}

interface ResizeDividerProps {
  panelRef: RefObject<HTMLElement>;
  containerRef?: RefObject<HTMLElement>;
  side: "left" | "right";
  minWidth: number;
  maxWidth: number;
  reserveWidth?: number | (() => number);
  label: string;
  value?: number;
  onResize: (width: number | undefined) => void;
  onCommit: (width: number) => void;
  onReset: () => void;
  resetHint?: string;
  className?: string;
  testId?: string;
}

export function ResizeDivider(props: ResizeDividerProps) {
  const current = useRef(props);
  current.current = props;
  const cancelDrag = useRef<(() => void) | null>(null);
  const generatedId = useId();
  const [panelId, setPanelId] = useState<string>();
  const [metrics, setMetrics] = useState({ min: props.minWidth, max: props.maxWidth, width: props.minWidth });

  const limits = useCallback(() => {
    const { panelRef, containerRef, minWidth, maxWidth, reserveWidth = 240 } = current.current;
    const container = containerRef?.current ?? panelRef.current?.parentElement;
    const available = container?.getBoundingClientRect().width ?? 0;
    const reserve = typeof reserveWidth === "function" ? reserveWidth() : reserveWidth;
    const max = Math.max(0, available > 0 ? Math.min(maxWidth, available - reserve) : maxWidth);
    return { min: Math.min(minWidth, max), max };
  }, []);

  useEffect(() => {
    const panel = props.panelRef.current;
    if (!panel) return;
    const assignedId = !panel.id;
    if (assignedId) panel.id = generatedId;
    setPanelId(panel.id);
    const measure = () => {
      const { min, max } = limits();
      const width = Math.round(panel.getBoundingClientRect().width);
      setMetrics((old) => old.min === min && old.max === max && old.width === width ? old : { min, max, width });
    };
    measure();
    const observer = typeof ResizeObserver === "undefined" ? null : new ResizeObserver(measure);
    observer?.observe(panel);
    const container = props.containerRef?.current ?? panel.parentElement;
    if (container) observer?.observe(container);
    window.addEventListener("resize", measure);
    return () => {
      observer?.disconnect(); window.removeEventListener("resize", measure);
      if (assignedId && panel.id === generatedId) panel.removeAttribute("id");
    };
  }, [props.panelRef, props.containerRef, props.minWidth, props.maxWidth, limits, generatedId]);

  useEffect(() => () => cancelDrag.current?.(), [props.onResize]);

  return <div role="separator" aria-label={props.label} aria-orientation="vertical"
    title={props.resetHint}
    aria-controls={panelId}
    aria-valuemin={Math.round(metrics.min)} aria-valuemax={Math.round(metrics.max)}
    aria-valuenow={metrics.width} aria-valuetext={`${metrics.width} pixels`}
    tabIndex={0} className={`resize-divider resize-divider--${props.side}${props.className ? ` ${props.className}` : ""}`}
    data-testid={props.testId}
    onDoubleClick={(event) => { event.preventDefault(); event.stopPropagation(); props.onReset(); }}
    onKeyDown={(event) => {
      if (event.key === "Tab" || event.key === "Escape"
        || ((event.ctrlKey || event.metaKey) && ["z", "y"].includes(event.key.toLowerCase()))) return;
      event.stopPropagation();
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      if (["ArrowUp", "ArrowDown", "Delete", "Backspace", " "].includes(event.key)) { event.preventDefault(); return; }
      if (!["ArrowLeft", "ArrowRight", "Home", "End", "Enter"].includes(event.key)) return;
      event.preventDefault();
      if (event.key === "Enter") { props.onReset(); return; }
      const width = props.panelRef.current?.getBoundingClientRect().width ?? metrics.width;
      const { min, max } = limits();
      const direction = (event.key === "ArrowRight" ? 1 : -1) * (props.side === "right" ? 1 : -1);
      const next = event.key === "Home" ? min : event.key === "End" ? max : width + direction * (event.shiftKey ? 40 : 10);
      props.onCommit(Math.min(max, Math.max(min, next)));
    }}
    onPointerDown={(event) => {
      if (event.button !== 0 || event.isPrimary === false || !Number.isFinite(event.clientX)
        || document.documentElement.hasAttribute("data-panel-resizing")) return;
      const panel = props.panelRef.current;
      const startWidth = panel?.getBoundingClientRect().width ?? 0;
      if (startWidth <= 0) return;
      event.preventDefault(); event.stopPropagation();
      const edge = event.currentTarget;
      const pointerId = event.pointerId, startX = event.clientX;
      const previous = props.value;
      let lastWidth = startWidth, moved = false, finished = false;
      const direction = props.side === "right" ? 1 : -1;
      if (document.activeElement === edge) edge.blur();
      document.documentElement.setAttribute("data-panel-resizing", "");
      try { edge.setPointerCapture(pointerId); } catch { /* window listeners also track uncaptured pointers. */ }

      const finish = (cancel: boolean) => {
        if (finished) return;
        finished = true;
        window.removeEventListener("pointermove", move, true);
        window.removeEventListener("pointerup", up, true);
        window.removeEventListener("pointercancel", pointerCancel, true);
        window.removeEventListener("keydown", key, true);
        window.removeEventListener("blur", abort);
        window.removeEventListener("resize", abort);
        edge.removeEventListener("lostpointercapture", abort);
        document.documentElement.removeAttribute("data-panel-resizing");
        cancelDrag.current = null;
        try { if (edge.hasPointerCapture(pointerId)) edge.releasePointerCapture(pointerId); } catch { /* the pointer may already be released. */ }
        if (moved) {
          if (cancel) props.onResize(previous);
          else props.onCommit(lastWidth);
        }
      };
      const move = (moveEvent: PointerEvent) => {
        if (moveEvent.pointerId !== pointerId || !Number.isFinite(moveEvent.clientX)) return;
        moveEvent.preventDefault(); moveEvent.stopPropagation();
        if (!moved && moveEvent.clientX === startX) return;
        const { min, max } = limits();
        const width = Math.min(max, Math.max(min, startWidth + direction * (moveEvent.clientX - startX)));
        if (width === lastWidth) return;
        moved = true; lastWidth = width;
        props.onResize(width);
      };
      const up = (upEvent: PointerEvent) => {
        if (upEvent.pointerId !== pointerId) return;
        move(upEvent); finish(false);
      };
      const pointerCancel = (cancelEvent: PointerEvent) => { if (cancelEvent.pointerId === pointerId) finish(true); };
      const abort = () => finish(true);
      const key = (keyEvent: KeyboardEvent) => {
        if (keyEvent.key !== "Escape") return;
        keyEvent.preventDefault(); keyEvent.stopImmediatePropagation(); finish(true);
      };
      cancelDrag.current = abort;
      window.addEventListener("pointermove", move, { capture: true, passive: false });
      window.addEventListener("pointerup", up, true);
      window.addEventListener("pointercancel", pointerCancel, true);
      window.addEventListener("keydown", key, true);
      window.addEventListener("blur", abort);
      window.addEventListener("resize", abort);
      edge.addEventListener("lostpointercapture", abort);
    }} />;
}
