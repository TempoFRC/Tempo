import type { AutoTimeline, PlaybackPose } from "../../features/autos/playbackTimeline";
import { createCommandFlashPlayer, type CommandFlash } from "./commandFlash";

export interface PlaybackAdvance { time: number; elapsedFrom?: number }

// RAF timestamp subtraction can leave a loop boundary within a picosecond of zero.
function cyclesAt(time: number, duration: number): number {
  const cycles = time / duration, nearest = Math.round(cycles);
  return Math.abs(time - nearest * duration) <= 1e-12 ? nearest : Math.floor(cycles);
}

/** Loop phase follows accumulated elapsed time, including steps spanning multiple loops. */
export function createPlaybackClock() {
  const result: PlaybackAdvance = { time: 0, elapsedFrom: undefined };
  let rendered: number | undefined, elapsed = 0, error = 0;
  return {
    reset() { rendered = undefined; },
    advance(cursor: number, dtSeconds: number, duration: number, loop = true): PlaybackAdvance {
      if (rendered !== cursor) { elapsed = cursor; error = 0; }
      result.time = cursor;
      result.elapsedFrom = undefined;
      if (duration > 0 && dtSeconds > 0) {
        const before = cyclesAt(elapsed, duration);
        // Compensated addition prevents frame-sized drift after repeated loops.
        const delta = dtSeconds - error, next = elapsed + delta;
        error = (next - elapsed) - delta;
        elapsed = next;
        const cycles = cyclesAt(elapsed, duration), phase = elapsed % duration;
        result.time = loop ? (Math.abs(elapsed - cycles * duration) <= 1e-12 ? 0 : phase) : Math.min(duration, elapsed);
        if ((!loop || cycles === before) && result.time > cursor) result.elapsedFrom = cursor;
      }
      rendered = result.time;
      return result;
    },
  };
}

/** Both canvases draw the pose and command cue from this single retained cursor sample. */
export function createPlaybackFramePlayer() {
  const player = createCommandFlashPlayer();
  const pose: PlaybackPose = { x: 0, y: 0, headingRad: 0, speed: 0 };
  const frame = { time: 0, pose: null as PlaybackPose | null, flash: player.state };
  let sampled = false, previousTimeline: AutoTimeline | null | undefined;
  let previousFlashes: readonly CommandFlash[] | undefined, previousTime = 0, previousPlaying = false, previousReduced = false;
  const needsSample = (timeline: AutoTimeline | null, flashes: readonly CommandFlash[], time: number, playing: boolean, reduced: boolean) =>
    !sampled || playing || previousPlaying !== playing || previousTimeline !== timeline || previousFlashes !== flashes
    || previousTime !== time || previousReduced !== reduced || player.fading();
  return {
    frame,
    needsSample,
    reset() { player.reset(); sampled = false; },
    sample(timeline: AutoTimeline | null, flashes: readonly CommandFlash[], time: number, playing: boolean, nowMs: number, reduced: boolean, elapsedFrom?: number) {
      if (!needsSample(timeline, flashes, time, playing, reduced)) return frame;
      const changedTimeline = previousTimeline !== timeline;
      if (changedTimeline) { player.reset(); elapsedFrom = undefined; }
      const cursor = Math.max(0, Math.min(timeline?.totalS ?? 0, time));
      if (!sampled || changedTimeline || cursor !== frame.time) frame.pose = timeline?.poseAt(cursor, pose) ?? null;
      frame.time = cursor;
      player.sample(flashes, cursor, playing, timeline?.totalS ?? 0, nowMs, reduced, elapsedFrom);
      sampled = true; previousTimeline = timeline; previousFlashes = flashes;
      previousTime = time; previousPlaying = playing; previousReduced = reduced;
      return frame;
    },
  };
}
