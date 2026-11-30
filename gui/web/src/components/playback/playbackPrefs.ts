import { create } from "zustand";

/** how many times real time playback runs. */
export type PlaybackSpeed = 0.5 | 1 | 2 | 4;
export const PLAYBACK_SPEEDS: readonly PlaybackSpeed[] = [0.5, 1, 2, 4];

/** the screen a timeline plays: a path or an auto. Each keeps its own Loop. */
export type PlaybackKind = "path" | "auto";

interface PlaybackPrefs {
  /** whether playback starts over at the end. A path loops unless turned off; an auto stops at its end unless turned on. */
  loop: Record<PlaybackKind, boolean>;
  speed: PlaybackSpeed;
  setLoop: (kind: PlaybackKind, loop: boolean) => void;
  setSpeed: (speed: PlaybackSpeed) => void;
}

/** the playback choices the Paths and Autos timelines share for the session. */
export const usePlaybackPrefs = create<PlaybackPrefs>((set) => ({
  loop: { path: true, auto: false },
  speed: 1,
  setLoop: (kind, loop) => set((state) => ({ loop: { ...state.loop, [kind]: loop } })),
  setSpeed: (speed) => set({ speed }),
}));
