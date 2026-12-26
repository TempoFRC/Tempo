import { useCallback, useEffect, useRef, useState, type MouseEvent, type PointerEvent as ReactPointerEvent } from "react";

/** Horizontal travel in CSS pixels that turns a press on a segment into a scrub. */
const DRAG_PX = 3;

/** A segment waits for a drag, a playhead can start at its current time, and empty track seeks on press. */
export function useTimelineScrub(enabled: boolean, seekAt: (clientX: number) => void) {
  const drag = useRef<{ pointer: number; x: number; scrubbing: boolean } | null>(null);
  const suppressClick = useRef(false);
  const [scrubbing, setScrubbing] = useState(false);

  const release = useCallback((event: Pick<PointerEvent, "pointerId">) => {
    const current = drag.current;
    if (!current || current.pointer !== event.pointerId) return;
    drag.current = null;
    suppressClick.current = current.scrubbing;
    setScrubbing(false);
  }, []);

  useEffect(() => {
    const reset = () => { drag.current = null; setScrubbing(false); };
    if (!enabled) { reset(); return; }
    // Until the drag crosses the threshold the segment keeps its click, so a release may land outside the track.
    window.addEventListener("blur", reset);
    window.addEventListener("pointerup", release, true);
    window.addEventListener("pointercancel", release, true);
    return () => {
      window.removeEventListener("blur", reset);
      window.removeEventListener("pointerup", release, true);
      window.removeEventListener("pointercancel", release, true);
    };
  }, [enabled, release]);

  const capture = (event: ReactPointerEvent<HTMLDivElement>) => {
    event.currentTarget.setPointerCapture?.(event.pointerId);
    setScrubbing(true);
  };
  const start = (event: ReactPointerEvent<HTMLDivElement>, mode: "segment" | "playhead" | "seek") => {
    if (!enabled || drag.current || event.button !== 0 || event.isPrimary === false) return;
    drag.current = { pointer: event.pointerId, x: event.clientX, scrubbing: mode !== "segment" };
    if (mode !== "segment") capture(event);
    if (mode === "seek") seekAt(event.clientX);
  };
  const track = {
    // A captured release can send the click to the row or omit it. Only the same gesture's pointer click is suppressed.
    onPointerDownCapture() { suppressClick.current = false; },
    onClickCapture(event: MouseEvent) {
      if (!suppressClick.current) return;
      suppressClick.current = false;
      if (event.detail > 0) event.stopPropagation();
    },
    onPointerMove(event: ReactPointerEvent<HTMLDivElement>) {
      const current = drag.current;
      if (!current || current.pointer !== event.pointerId) return;
      if (!current.scrubbing) {
        if (Math.abs(event.clientX - current.x) < DRAG_PX) return;
        current.scrubbing = true;
        capture(event);
      }
      seekAt(event.clientX);
    },
    onLostPointerCapture(event: ReactPointerEvent<HTMLDivElement>) {
      if (event.target === event.currentTarget) release(event);
    },
  };
  return { scrubbing, start, track };
}
