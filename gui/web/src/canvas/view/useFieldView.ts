import { useCallback, useEffect, useLayoutEffect, useRef, useState, type RefObject } from "react";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { setFieldEditHeld } from "./fieldEditHold";
import { observeCanvasSize } from "./observeCanvasSize";
import { cameraTransform, fitFieldCamera, fitPointsCamera, panFieldCamera, zoomFieldCamera,
  type AuthoringAlliance, type CameraFrame, type FieldCamera, type FieldFocus } from "./fieldCamera";
import type { FieldOrigin, FieldTransform } from "./transform";
import type { BlueEnd } from "./fieldFrame";
import { commandIn } from "../../features/keybinds/keybindStore";

/** the field command a key press on the focused field runs. */
export function fieldCommand(e: KeyboardEvent): "field.zoomIn" | "field.zoomOut" | "field.fit" | "field.pan" | "field.leavePan" | null {
  return commandIn(e, "field") as "field.zoomIn" | "field.zoomOut" | "field.fit" | "field.pan" | "field.leavePan" | null;
}

/** whether a key press leaves pan mode: Escape with any modifiers, or the command's other chord. */
export function leavesPan(e: KeyboardEvent): boolean {
  return fieldCommand(e) === "field.leavePan";
}

interface FieldViewOptions {
  documentKey: string | null;
  fieldLen: number; fieldWid: number;
  alliance: AuthoringAlliance;
  origin?: FieldOrigin;
  /** the end of x the blue half is on, for the alliance focus; low when absent. */
  blueEnd?: BlueEnd;
  margin?: (width: number, dpr: number) => number;
  /** the margin above and below the field in canvas pixels, for bars that float over the canvas; `margin` when absent. */
  marginY?: (dpr: number) => number;
  /** what Fit frames, or a reader of it called when the view fits and when the page renders. */
  points: readonly { x: number; y: number }[] | (() => readonly { x: number; y: number }[]);
  session?: FieldViewSession;
}
const pointsOf = (o: FieldViewOptions) => typeof o.points === "function" ? o.points() : o.points;
const geometryKey = (o: FieldViewOptions) => `${o.fieldLen}|${o.fieldWid}|${o.alliance}|${o.origin ?? ""}|${o.blueEnd ?? ""}`;
interface ViewState { focus: FieldFocus; camera: FieldCamera | null; pan: boolean; }

/** the half a focus shows, as the view controls name it: the alliance focus is that alliance's side, or the full field for a neutral route. */
export function shownFocus(focus: FieldFocus, alliance: AuthoringAlliance): "full" | "blue" | "red" {
  if (focus === "alliance") return alliance === "neutral" ? "full" : alliance;
  return focus;
}

/** A page shares its camera across the canvases used for editing and playback. */
export interface FieldViewSession {
  current?: { documentKey: string | null; geometry: string; state: ViewState };
}

/** View state belongs to the editor page and never enters document history or export. */
export function useFieldView(canvasRef: RefObject<HTMLCanvasElement>, options: FieldViewOptions) {
  const initial = (): ViewState => ({ focus: useSettingsStore.getState().defaultFieldFocus, camera: null, pan: false });
  const geometry = geometryKey(options);
  const saved = options.session?.current;
  const [view, setView] = useState<ViewState>(() => saved?.documentKey === options.documentKey && saved.geometry === geometry ? saved.state : initial());
  const viewRef = useRef(view);
  const optionsRef = useRef(options);
  optionsRef.current = options;
  const [, resizeVersion] = useState(0);
  const panDrag = useRef<{ pointer: number; x: number; y: number; frame: CameraFrame; camera: FieldCamera; cursor: string } | null>(null);
  const editingPointer = useRef<number | null>(null);
  const suppressClick = useRef(false);

  const update = useCallback((patch: Partial<ViewState>) => {
    viewRef.current = { ...viewRef.current, ...patch };
    const o = optionsRef.current;
    if (o.session) o.session.current = { documentKey: o.documentKey,
      geometry: geometryKey(o), state: viewRef.current };
    setView(viewRef.current);
  }, []);
  const frame = useCallback((): CameraFrame => {
    const canvas = canvasRef.current;
    const o = optionsRef.current;
    const width = canvas?.width ?? 1, height = canvas?.height ?? 1, dpr = window.devicePixelRatio || 1;
    // a short canvas keeps at least half its height for the field.
    return { width, height,
      fieldLen: o.fieldLen, fieldWid: o.fieldWid, origin: o.origin, blueEnd: o.blueEnd,
      margin: o.margin?.(width, dpr) ?? 16 * dpr, marginY: o.marginY ? Math.min(o.marginY(dpr), height / 4) : undefined };
  }, [canvasRef]);
  const camera = useCallback(() => viewRef.current.camera
    ?? fitFieldCamera(frame(), viewRef.current.focus, optionsRef.current.alliance), [frame]);
  // one transform per distinct (canvas size, DPR, field, camera) tuple: every
  // frame, pointer move and coordinate readout asks for it.
  const lastTransform = useRef<{ key: unknown[]; transform: FieldTransform } | null>(null);
  const getTransform = useCallback((): FieldTransform => {
    const canvas = canvasRef.current, o = optionsRef.current, v = viewRef.current;
    const key = [canvas?.width, canvas?.height, window.devicePixelRatio || 1, o.fieldLen, o.fieldWid, o.origin, o.blueEnd, o.margin, o.marginY,
      o.alliance, v.camera, v.focus];
    const last = lastTransform.current;
    if (last && key.every((value, index) => Object.is(value, last.key[index]))) return last.transform;
    const transform = cameraTransform(frame(), camera());
    lastTransform.current = { key, transform };
    return transform;
  }, [canvasRef, frame, camera]);
  const cancelGesture = useCallback(() => {
    const canvas = canvasRef.current;
    const drag = panDrag.current;
    const pointer = drag?.pointer ?? editingPointer.current;
    panDrag.current = null;
    if (editingPointer.current != null) { editingPointer.current = null; setFieldEditHeld(false); }
    if (!canvas) return;
    if (drag) {
      suppressClick.current = true;
      canvas.style.cursor = viewRef.current.pan ? "grab" : drag.cursor;
    }
    if (pointer != null && canvas.hasPointerCapture?.(pointer)) canvas.releasePointerCapture(pointer);
  }, [canvasRef]);

  const previousDocument = useRef(options.documentKey);
  const previousGeometry = useRef(geometry);
  useLayoutEffect(() => {
    cancelGesture();
    const held = options.session?.current;
    if (held?.documentKey === options.documentKey) {
      update(held.geometry === geometry ? held.state : { ...held.state, camera: null });
    } else if (previousDocument.current !== options.documentKey) update(initial());
    else if (previousGeometry.current !== geometry) update({ camera: null });
    else update({});
    previousDocument.current = options.documentKey;
    previousGeometry.current = geometry;
  }, [options.documentKey, options.session, geometry, update, cancelGesture]);

  const focusOn = useCallback((focus: FieldFocus) => {
    if (editingPointer.current != null || panDrag.current) return;
    update({ focus, camera: null });
  }, [update]);
  const setPan = useCallback((pan: boolean) => {
    if (editingPointer.current != null || panDrag.current) return;
    update({ pan });
  }, [update]);
  const togglePan = useCallback(() => setPan(!viewRef.current.pan), [setPan]);
  const zoomBy = useCallback((factor: number, anchor?: [number, number]) => {
    if (editingPointer.current != null || panDrag.current) return;
    const f = frame();
    update({ camera: zoomFieldCamera(f, camera(), factor, anchor ?? [f.width / 2, f.height / 2]) });
  }, [frame, camera, update]);
  const fitPoints = useCallback(() => {
    if (editingPointer.current != null || panDrag.current) return;
    update({ camera: fitPointsCamera(frame(), pointsOf(optionsRef.current)) });
  }, [frame, update]);
  /** Escape, or Leave pan mode's other chord, leaves pan mode or drops a pan drag, and nothing else hears it. */
  const escapePan = useCallback((e: KeyboardEvent) => {
    if ((!viewRef.current.pan && !panDrag.current) || !leavesPan(e)) return;
    const target = e.target as HTMLElement | null;
    if (target?.closest?.('input, textarea, select, [role="combobox"]') || target?.isContentEditable) return;
    e.preventDefault(); e.stopImmediatePropagation();
    update({ pan: false });
    cancelGesture();
    suppressClick.current = true;
  }, [update, cancelGesture]);
  // in the capture phase, so this listener runs before the editor documents'
  // key listener (app/editorDocuments.ts) however late the field mounts: a
  // path field opened inside the auto page mounts after the page registered
  // its documents.
  useLayoutEffect(() => {
    window.addEventListener("keydown", escapePan, true);
    return () => window.removeEventListener("keydown", escapePan, true);
  }, [escapePan]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const pixel = (e: { clientX: number; clientY: number }): [number, number] => {
      const r = canvas.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      return [(e.clientX - r.left) * dpr, (e.clientY - r.top) * dpr];
    };
    const consume = (e: Event) => { e.preventDefault(); e.stopImmediatePropagation(); };
    const down = (e: PointerEvent) => {
      const pointer = e.pointerId ?? 0;
      if (panDrag.current || (editingPointer.current != null && editingPointer.current !== pointer)) { consume(e); return; }
      suppressClick.current = false;
      if (e.button === 1 || (e.button === 0 && viewRef.current.pan)) {
        const [x, y] = pixel(e);
        panDrag.current = { pointer, x, y, frame: frame(), camera: camera(), cursor: canvas.style.cursor };
        canvas.focus({ preventScroll: true });
        canvas.setPointerCapture?.(pointer);
        canvas.style.cursor = "grabbing";
        consume(e);
      } else if (e.button === 0) {
        editingPointer.current = pointer;
        setFieldEditHeld(true);
      }
    };
    const move = (e: PointerEvent) => {
      if (editingPointer.current != null && editingPointer.current !== (e.pointerId ?? 0)) { consume(e); return; }
      const drag = panDrag.current;
      if (!drag) {
        if (viewRef.current.pan) { canvas.style.cursor = "grab"; consume(e); }
        return;
      }
      if ((e.pointerId ?? 0) === drag.pointer) {
        const [x, y] = pixel(e);
        update({ camera: panFieldCamera(drag.frame, drag.camera, x - drag.x, y - drag.y) });
      }
      consume(e);
    };
    const up = (e: PointerEvent) => {
      const pointer = e.pointerId ?? 0;
      if (editingPointer.current != null && editingPointer.current !== pointer) { consume(e); return; }
      if (editingPointer.current === pointer) { editingPointer.current = null; setFieldEditHeld(false); }
      const drag = panDrag.current;
      if (!drag) return;
      if (pointer === drag.pointer) {
        cancelGesture();
        suppressClick.current = true;
      }
      consume(e);
    };
    const click = (e: MouseEvent) => {
      if (suppressClick.current || viewRef.current.pan) { suppressClick.current = false; consume(e); }
    };
    const wheel = (e: WheelEvent) => {
      e.preventDefault();
      const delta = e.deltaY * (e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? canvas.clientHeight : 1);
      if (!Number.isFinite(delta) || delta === 0) return;
      zoomBy(Math.exp(-Math.max(-500, Math.min(500, delta)) * 0.002), pixel(e));
    };
    const key = (e: KeyboardEvent) => {
      // field commands require canvas focus. Their default chords hold no
      // Ctrl or Cmd, so browser zoom keeps Ctrl/Cmd with + and -.
      const command = fieldCommand(e);
      if (command === "field.zoomIn") { consume(e); zoomBy(1.25); }
      else if (command === "field.zoomOut") { consume(e); zoomBy(0.8); }
      else if (command === "field.fit") { consume(e); fitPoints(); }
      else if (command === "field.pan") { consume(e); togglePan(); }
      else escapePan(e);
    };
    const lostCapture = (e: PointerEvent) => {
      const pointer = panDrag.current?.pointer ?? editingPointer.current;
      if (pointer != null && pointer !== (e.pointerId ?? 0)) { consume(e); return; }
      cancelGesture();
    };
    const releaseEdit = (e: PointerEvent) => {
      if ((e.pointerId ?? 0) === editingPointer.current) { editingPointer.current = null; setFieldEditHeld(false); }
    };
    // a resize drops a pan, whose start frame no longer matches the canvas. An
    // edit keeps its pointer: the page reads the transform again on every move,
    // and the Code view's width follows the code, so a drag that changes the
    // code can resize the field under the pointer.
    const stopObserving = observeCanvasSize(canvas, () => {
      if (panDrag.current) cancelGesture();
      resizeVersion((v) => v + 1);
    });
    canvas.addEventListener("pointerdown", down, true);
    canvas.addEventListener("pointermove", move, true);
    canvas.addEventListener("pointerup", up, true);
    canvas.addEventListener("pointercancel", up, true);
    canvas.addEventListener("lostpointercapture", lostCapture, true);
    canvas.addEventListener("click", click, true);
    canvas.addEventListener("wheel", wheel, { passive: false });
    canvas.addEventListener("keydown", key);
    window.addEventListener("blur", cancelGesture);
    window.addEventListener("pointerup", releaseEdit);
    window.addEventListener("pointercancel", releaseEdit);
    return () => {
      cancelGesture(); stopObserving();
      canvas.removeEventListener("pointerdown", down, true);
      canvas.removeEventListener("pointermove", move, true);
      canvas.removeEventListener("pointerup", up, true);
      canvas.removeEventListener("pointercancel", up, true);
      canvas.removeEventListener("lostpointercapture", lostCapture, true);
      canvas.removeEventListener("click", click, true);
      canvas.removeEventListener("wheel", wheel);
      canvas.removeEventListener("keydown", key);
      window.removeEventListener("blur", cancelGesture);
      window.removeEventListener("pointerup", releaseEdit);
      window.removeEventListener("pointercancel", releaseEdit);
    };
  }, [canvasRef, frame, camera, zoomBy, fitPoints, togglePan, update, cancelGesture, escapePan]);

  return { getTransform, focusOn, zoomBy, fitPoints,
    togglePan, setPan,
    focus: view.camera ? null : shownFocus(view.focus, options.alliance),
    zoom: camera().zoom, pan: view.pan, alliance: options.alliance,
    hasPoints: pointsOf(options).some((p) => Number.isFinite(p.x) && Number.isFinite(p.y)),
  };
}

export type FieldView = ReturnType<typeof useFieldView>;
