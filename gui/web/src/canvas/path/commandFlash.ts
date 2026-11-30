import type { NamedCommand } from "../../features/robot/robotStore";
import { commandColor, commandIdentity, type CommandPalette } from "../../features/bindings/commandColor";
import type { AutoTimeline } from "../../features/autos/playbackTimeline";

export interface CommandFlash { readonly startS: number; readonly endS: number; readonly color: string }
export interface CommandFlashState { color: string; alpha: number }
const ATTACK_S = 0.22, FADE_S = 0.32, HOLD = 0.2, PEAK = 0.7;

/** Sampling writes into one retained object, including during overlapping commands and seeks. */
export function sampleCommandFlash(flashes: readonly CommandFlash[], time: number, reduced: boolean, out: CommandFlashState): CommandFlashState {
  out.alpha = 0;
  out.color = "";
  if (!Number.isFinite(time)) return out;
  for (let i = 0; i < flashes.length; i++) {
    const flash = flashes[i];
    const age = time - flash.startS;
    if (age < 0) continue;
    const end = Math.max(flash.endS, flash.startS + ATTACK_S);
    let alpha: number;
    if (reduced) alpha = time < end + FADE_S ? HOLD : 0;
    else if (age < ATTACK_S) alpha = PEAK + (HOLD - PEAK) * age / ATTACK_S;
    else alpha = time <= end ? HOLD : HOLD * Math.max(0, 1 - (time - end) / FADE_S);
    if (alpha > 0 && alpha >= out.alpha) { out.alpha = alpha; out.color = flash.color; }
  }
  return out;
}

/** Pauses hold the cue; a completed timeline lets its final cue fade on the display clock. */
export function createCommandFlashPlayer() {
  const state: CommandFlashState = { color: "", alpha: 0 };
  let cursor = -1, tailAt: number | null = null, wasPlaying = false;
  return {
    state,
    fading() { return tailAt != null && state.alpha > 0; },
    reset() { cursor = -1; tailAt = null; wasPlaying = false; state.alpha = 0; state.color = ""; },
    sample(flashes: readonly CommandFlash[], time: number, playing: boolean, total: number, nowMs: number, reduced: boolean, elapsedFrom?: number) {
      const finishingZero = total === 0 && (wasPlaying || tailAt != null);
      wasPlaying = playing;
      if (time !== cursor || playing) tailAt = null;
      cursor = time;
      if (!playing && time <= 0 && !finishingZero) { state.alpha = 0; state.color = ""; return state; }
      if (!playing && time >= total && (total > 0 || finishingZero)) tailAt ??= nowMs;
      sampleCommandFlash(flashes, time + (tailAt == null ? 0 : Math.max(0, nowMs - tailAt) / 1000), reduced, state);
      // Only the playback clock supplies elapsed intervals; seeks sample their destination.
      if (elapsedFrom != null && elapsedFrom >= 0 && time > elapsedFrom) for (const flash of flashes) {
        if (elapsedFrom < flash.startS && flash.startS <= time) {
          state.alpha = reduced ? HOLD : PEAK;
          state.color = flash.color;
        }
      }
      return state;
    },
  };
}

/** Flash colors decorate the playback schedule without changing its command intervals. */
export function commandFlashes(timeline: Pick<AutoTimeline, "commands">, commands: readonly NamedCommand[], palette: CommandPalette): CommandFlash[] {
  return timeline.commands.map((interval) => ({ startS: interval.startS, endS: interval.endS,
    color: commandColor("id" in interval.command ? interval.command.id : commandIdentity(interval.command.name, commands), palette) }));
}
