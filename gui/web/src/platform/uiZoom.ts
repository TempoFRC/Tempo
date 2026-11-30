// Browser-style zoom for the desktop app.
//
// Ctrl+= / Ctrl++ / Ctrl+- / Ctrl+0 and Ctrl+wheel (Cmd on macOS) step the
// whole page through the levels Chromium uses. The shell applies the level to
// the webview and remembers it across launches (desktop/src/zoom.rs); App
// Settings shows and sets the same level through this store. A wheel event a
// handler already consumed, such as the field canvas zooming the field, is
// left alone. The browser build installs nothing, so the browser's own zoom
// keeps these keys.

import { create } from "zustand";
import { isMac } from "../features/keybinds/chord";

/** Chromium's zoom levels. */
export const ZOOM_LEVELS = [0.25, 0.33, 0.5, 0.67, 0.75, 0.8, 0.9, 1, 1.1, 1.25, 1.5, 1.75, 2, 2.5, 3, 4, 5] as const;
export const MIN_ZOOM = ZOOM_LEVELS[0];
export const MAX_ZOOM = ZOOM_LEVELS[ZOOM_LEVELS.length - 1];
/** wheel travel, in pixels, per zoom step: one mouse-wheel notch, which WebKit scrolls as one 40 px line. */
export const WHEEL_STEP_PX = 40;
/** a pause this long (ms) between wheel events starts a new gesture. */
const WHEEL_GESTURE_MS = 400;

export type ZoomAction = "in" | "out" | "reset";

const EPSILON = 1e-3;

/** the next level beyond `level` in `direction`, or `level` at either end. */
export function stepZoom(level: number, direction: 1 | -1): number {
  if (direction > 0) return ZOOM_LEVELS.find((l) => l > level + EPSILON) ?? MAX_ZOOM;
  return [...ZOOM_LEVELS].reverse().find((l) => l < level - EPSILON) ?? MIN_ZOOM;
}

export function applyZoomAction(level: number, action: ZoomAction): number {
  return action === "reset" ? 1 : stepZoom(level, action === "in" ? 1 : -1);
}

export function zoomPercent(level: number): string {
  return `${Math.round(level * 100)}%`;
}

type KeyLike = Pick<KeyboardEvent, "key" | "code" | "ctrlKey" | "metaKey" | "altKey">;

/** the zoom a key press asks for: the platform's command key with =, +, - or 0. */
export function zoomShortcut(event: KeyLike, mac = isMac()): ZoomAction | null {
  const command = mac ? event.metaKey && !event.ctrlKey : event.ctrlKey && !event.metaKey;
  if (!command || event.altKey) return null;
  if (event.key === "=" || event.key === "+" || event.code === "NumpadAdd") return "in";
  if (event.key === "-" || event.key === "_" || event.code === "NumpadSubtract") return "out";
  if (event.key === "0" || event.code === "Digit0" || event.code === "Numpad0") return "reset";
  return null;
}

/** a wheel event's vertical travel in pixels. */
export function wheelPixels(event: Pick<WheelEvent, "deltaY" | "deltaMode">): number {
  return event.deltaY * (event.deltaMode === 1 ? 40 : event.deltaMode === 2 ? 800 : 1);
}

/**
 * The steps a gesture's accumulated travel completes, and the travel left
 * over. Wheel up (negative travel) zooms in.
 */
export function wheelSteps(travel: number): { steps: number; rest: number } {
  const steps = Math.trunc(travel / WHEEL_STEP_PX);
  return { steps: steps === 0 ? 0 : -steps, rest: travel - steps * WHEEL_STEP_PX };
}

type TauriInvoke = <T>(cmd: string, args?: Record<string, unknown>) => Promise<T>;

/** the shell's invoke, outside the practice guard: zoom is a device setting, not workspace data. */
function shellInvoke(): TauriInvoke | null {
  const tauri = (window as unknown as { __TAURI__?: { core?: { invoke?: TauriInvoke } } }).__TAURI__;
  return tauri?.core?.invoke ?? null;
}

interface UiZoomState {
  level: number;
  /** false in the browser, where the browser's own zoom applies. */
  available: boolean;
  hydrate: () => Promise<void>;
  setLevel: (level: number) => Promise<void>;
  zoom: (action: ZoomAction) => Promise<void>;
}

export const useUiZoomStore = create<UiZoomState>((set, get) => {
  // The store's level is the latest one requested, and the shell is told one
  // level at a time. A level requested while a call is out waits for it, and
  // only the newest waiting level is sent, so an answer can never stand in
  // for a newer request.
  let edits = 0;
  let waiting: number | null = null;
  let sending: Promise<void> | null = null;
  const send = async (invoke: TauriInvoke) => {
    while (waiting !== null) {
      const level = waiting;
      waiting = null;
      try {
        const applied = await invoke<number>("set_ui_zoom", { level });
        // the shell clamps; its answer stands only for the newest request.
        if (waiting === null && get().level === level && Number.isFinite(applied) && applied !== level) set({ level: applied });
      } catch { /* the webview keeps its previous zoom; the store keeps the request */ }
    }
    sending = null;
  };
  return {
    level: 1,
    available: false,
    hydrate: async () => {
      const invoke = shellInvoke();
      if (!invoke) { set({ available: false, level: 1 }); return; }
      set({ available: true });
      const before = edits;
      try {
        const level = await invoke<number>("ui_zoom");
        // a level chosen while the stored one was being read wins over it.
        if (edits === before && Number.isFinite(level)) set({ level });
      } catch { /* the default level stands */ }
    },
    setLevel: (requested) => {
      const invoke = shellInvoke();
      if (!invoke || !Number.isFinite(requested)) return Promise.resolve();
      const level = Math.min(MAX_ZOOM, Math.max(MIN_ZOOM, requested));
      edits += 1;
      set({ level });
      waiting = level;
      sending ??= send(invoke);
      return sending;
    },
    zoom: (action) => get().setLevel(applyZoomAction(get().level, action)),
  };
});

/** listen for the zoom keys and Ctrl+wheel on the desktop app. Returns a teardown. */
export function installZoomControls(target: Window = window, mac = isMac()): () => void {
  if (!shellInvoke()) return () => {};
  const store = useUiZoomStore;
  void store.getState().hydrate();
  let travel = 0;
  let lastWheel = Number.NEGATIVE_INFINITY;
  const keydown = (event: KeyboardEvent) => {
    if (event.defaultPrevented) return;
    const action = zoomShortcut(event, mac);
    if (!action) return;
    event.preventDefault();
    void store.getState().zoom(action);
  };
  const wheel = (event: WheelEvent) => {
    const command = mac ? event.metaKey : event.ctrlKey;
    if (!command || event.defaultPrevented || event.deltaY === 0) return;
    event.preventDefault();
    const starts = event.timeStamp - lastWheel > WHEEL_GESTURE_MS;
    lastWheel = event.timeStamp;
    if (starts) {
      // a gesture's first event steps at once, however small, as a browser's does.
      travel = 0;
      void store.getState().zoom(event.deltaY < 0 ? "in" : "out");
      return;
    }
    const { steps, rest } = wheelSteps(travel + wheelPixels(event));
    travel = rest;
    if (steps === 0) return;
    let level = store.getState().level;
    for (let i = 0; i < Math.abs(steps); i++) level = stepZoom(level, steps > 0 ? 1 : -1);
    void store.getState().setLevel(level);
  };
  target.addEventListener("keydown", keydown);
  target.addEventListener("wheel", wheel, { passive: false });
  return () => {
    target.removeEventListener("keydown", keydown);
    target.removeEventListener("wheel", wheel);
  };
}
