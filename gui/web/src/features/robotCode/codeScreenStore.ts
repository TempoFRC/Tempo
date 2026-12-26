import { create } from "zustand";

/**
 * The rows the Code screen lists. `setup`, `autos` and `poses` are the pieces
 * of generated code: the robot config, the autos with their paths and the
 * waypoints. `call` is the configure call, which is only ever copied; `pack`
 * is the game pack in the browser build, exported as a file; `deploy` is the
 * field copy in the robot project, `gradle` the build.gradle Tempo's
 * annotation processor goes in, `constants` the first connected constants
 * file and `constants:<path>` each other one, and `bindings` the commands
 * and sensors found in the robot project.
 */
export type CodeFileId = "autos" | "poses" | "setup" | "call" | "create" | "pack" | "deploy" | "gradle" | "constants" | `constants:${string}` | "bindings";
export type CodePanelTab = "files" | "activity" | "checks";
export type CodeView = "changes" | "whole" | "place";

/** the Code screen's route ids: `waypoints` names the poses file, as lesson links and older routes spell it. */
export const routeOfFile = (id: CodeFileId) => id === "poses" ? "waypoints" : id;
export const fileOfRoute = (route: string | undefined): CodeFileId | null => {
  if (!route) return null;
  if (route === "waypoints") return "poses";
  if (route.startsWith("constants:")) return route as CodeFileId;
  return (["autos", "poses", "setup", "call", "create", "pack", "deploy", "gradle", "constants", "bindings"] as const).find((id) => id === route) ?? null;
};

interface CodeScreenState {
  tab: CodePanelTab;
  view: CodeView;
  /** files whose Changes view was unfolded, kept while the app runs. */
  unfolded: Partial<Record<CodeFileId, boolean>>;
  setupOpen: boolean;
  setupStep: number;
  setTab: (tab: CodePanelTab) => void;
  setView: (view: CodeView) => void;
  unfold: (id: CodeFileId) => void;
  toggleSetup: () => void;
  closeSetup: () => void;
  setSetupStep: (step: number) => void;
}

export const useCodeScreenStore = create<CodeScreenState>((set, get) => ({
  tab: "files",
  view: "changes",
  unfolded: {},
  setupOpen: false,
  setupStep: 0,
  setTab: (tab) => set({ tab }),
  setView: (view) => set({ view }),
  unfold: (id) => set({ unfolded: { ...get().unfolded, [id]: true } }),
  // opening the guide always starts it at its first step.
  toggleSetup: () => set({ setupOpen: !get().setupOpen, setupStep: 0 }),
  closeSetup: () => set({ setupOpen: false, setupStep: 0 }),
  setSetupStep: (setupStep) => set({ setupStep }),
}));
