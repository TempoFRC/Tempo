import { useCallback, useEffect, useRef } from "react";
import { flushSync } from "react-dom";
import { flushCodeBuffers } from "../../code/useCodeBuffer";
import { commandIn } from "../keybinds/keybindStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { createPlaybackClock } from "../../canvas/path/playback";
import { usePlaybackPrefs } from "../../components/playback/playbackPrefs";

let advanceFrame: ((timestamp: number) => void) | null = null;
const advanced: { timestamp: number; cursor: number; seekVersion: number; timeline: unknown; elapsedFrom?: number } = { timestamp: -1, cursor: 0, seekVersion: -1, timeline: undefined };

/** The canvas advances the same clock before drawing, regardless of RAF callback order. */
export function advanceAutoPlayback(timestamp: number): number | undefined {
  advanceFrame?.(timestamp);
  const state = useAutoEditorStore.getState();
  if (advanced.timestamp === timestamp && advanced.cursor === state.cursorS
    && advanced.seekVersion === state.seekVersion && advanced.timeline === state.timeline) return advanced.elapsedFrom;
}

/** The timeline owns playback even when the selected drive mounts a path editor. */
export function useAutoPlayback(total: number, blocked: boolean) {
  const playing = useAutoEditorStore((state) => state.playing);
  const latest = useRef({ total, blocked });
  latest.current = { total, blocked };
  const toggle = useCallback(() => {
    // Validation holds must settle before playback reads the committed source.
    flushSync(flushCodeBuffers);
    const { total, blocked } = latest.current;
    const state = useAutoEditorStore.getState();
    if (blocked || (total <= 0 && state.timeline.commands.length === 0) || state.codeBlocked) return;
    if (state.cursorS >= total) state.setCursorS(0);
    state.setPlaying(!state.playing);
  }, []);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.defaultPrevented || event.isComposing || commandIn(event, "autos") !== "autos.playback") return;
      if (event.target instanceof Element && event.target.closest('[role="dialog"], [role="alertdialog"]')) return;
      event.preventDefault();
      event.stopPropagation();
      if (!event.repeat) {
        const input = event.target;
        if (input instanceof HTMLInputElement) {
          flushSync(() => input.blur());
          if (input.isConnected) input.focus();
        }
        toggle();
      }
    };
    window.addEventListener("keydown", onKey, true);
    return () => window.removeEventListener("keydown", onKey, true);
  }, [toggle]);

  useEffect(() => {
    if (!playing) return;
    if (blocked || (total <= 0 && useAutoEditorStore.getState().timeline.commands.length === 0)) {
      useAutoEditorStore.getState().setPlaying(false); return;
    }
    let frame = 0, last: number | null = null;
    const clock = createPlaybackClock();
    let timeline = useAutoEditorStore.getState().timeline, seekVersion = useAutoEditorStore.getState().seekVersion;
    const advance = (timestamp: number) => {
      const state = useAutoEditorStore.getState();
      if (!state.playing || last === timestamp) return;
      if (timeline !== state.timeline || seekVersion !== state.seekVersion) {
        clock.reset(); last = null; timeline = state.timeline; seekVersion = state.seekVersion;
      }
      if (last == null && total === 0) {
        last = timestamp; return;
      }
      const delta = last == null ? 0 : Math.max(0, (timestamp - last) / 1000);
      last = timestamp;
      const prefs = usePlaybackPrefs.getState();
      const step = clock.advance(state.cursorS, delta * prefs.speed, total, prefs.loop.auto);
      useAutoEditorStore.setState({ cursorS: step.time });
      advanced.timestamp = timestamp; advanced.cursor = step.time; advanced.seekVersion = seekVersion;
      advanced.timeline = timeline; advanced.elapsedFrom = step.elapsedFrom;
      if (step.time >= total) state.setPlaying(false);
    };
    advanceFrame = advance;
    const tick = (timestamp: number) => {
      advance(timestamp);
      if (useAutoEditorStore.getState().playing) frame = requestAnimationFrame(tick);
    };
    frame = requestAnimationFrame(tick);
    return () => { cancelAnimationFrame(frame); if (advanceFrame === advance) advanceFrame = null; };
  }, [playing, total, blocked]);

  useEffect(() => () => useAutoEditorStore.getState().setPlaying(false), []);
  return toggle;
}
