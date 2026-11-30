import { createStore } from "zustand/vanilla";
import type { PlanResult } from "../planner/types";
import { practiceRealm } from "../workspace/activity";
import type { PracticeCodeDraft } from "./codeDrafts";
import type { AutoTimeline } from "../features/autos/playbackTimeline";

export type PracticeSignal =
  | { kind: "plan"; generation: number; stamp: string; plan: PlanResult | null; routed: boolean; error?: string }
  | { kind: "auto-plan"; generation: number; stamp: string; timeline: AutoTimeline; routed: boolean; error?: string }
  | { kind: "code"; draft: PracticeCodeDraft }
  | { kind: "workspace-export" | "workspace-import"; contents: string }
  | { kind: "retry" };
export const practiceState = createStore<{
  plan?: Extract<PracticeSignal, { kind: "plan" }>;
  auto?: Extract<PracticeSignal, { kind: "auto-plan" }>;
  code?: PracticeCodeDraft;
  exported?: string;
  imported?: string;
}>(() => ({}));
let generation = 0;
const listeners = new Set<(signal: PracticeSignal) => void>();
export const practiceGeneration = () => generation;
export const invalidatePractice = () => ++generation;
export function practiceSignal(signal: PracticeSignal): void {
  if (!practiceRealm()) return;
  if ((signal.kind === "plan" || signal.kind === "auto-plan") && signal.generation !== generation) return;
  if (signal.kind === "plan") practiceState.setState({ plan: signal });
  if (signal.kind === "auto-plan") practiceState.setState({ auto: signal });
  if (signal.kind === "code") practiceState.setState({ code: signal.draft });
  if (signal.kind === "workspace-export") practiceState.setState({ exported: signal.contents });
  if (signal.kind === "workspace-import") practiceState.setState({ imported: signal.contents });
  listeners.forEach((listener) => listener(signal));
}
export function observePractice(listener: (signal: PracticeSignal) => void): () => void {
  listeners.add(listener);
  return () => { listeners.delete(listener); };
}
