import type { Lang } from "../planner/types";
import { createStore } from "zustand/vanilla";
import { practiceRealm } from "../workspace/activity";

export interface PracticeCodeDraft { text: string; language: Lang; document: string; valid: boolean; pending?: boolean }
export const practiceCodeState = createStore<{ drafts: Record<string, PracticeCodeDraft> }>(() => ({ drafts: {} }));
export function practiceCodeDraft(document: string, language: Lang): PracticeCodeDraft | undefined {
  return practiceRealm() ? practiceCodeState.getState().drafts[`${document}:${language}`] : undefined;
}
export function rememberPracticeCode(draft: PracticeCodeDraft): void {
  if (!practiceRealm()) return;
  const drafts = { ...practiceCodeState.getState().drafts };
  const key = `${draft.document}:${draft.language}`;
  if (draft.valid) delete drafts[key]; else drafts[key] = draft;
  practiceCodeState.setState({ drafts });
}
export const captureCodeDrafts = () => structuredClone(practiceCodeState.getState().drafts);
export function restoreCodeDrafts(value: Record<string, PracticeCodeDraft> = {}): void {
  if (practiceRealm()) practiceCodeState.setState({ drafts: structuredClone(value) });
}
