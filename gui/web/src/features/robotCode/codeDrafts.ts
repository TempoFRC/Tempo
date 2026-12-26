import { create } from "zustand";
import { canSaveWorkspaceEdits } from "../bindings/bindingsStore";
import { readConnectedConstants, sourceConstantScope } from "../robot/constantStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { discoverRobotConfig } from "../sync/configSource";
import { applyImportedConfig } from "../sync/configUpdates";
import { liveOn, useCodeSyncStore } from "../sync/syncStore";
import { workspaceGeneration } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";
import type { CodeFile } from "./codeFiles";

export interface CodeDraft { base: string; text: string }

interface CodeDrafts {
  drafts: Readonly<Record<string, CodeDraft>>;
  edit(key: string, base: string, text: string): void;
  useCurrentBase(key: string, base: string): void;
  reset(key: string): void;
}

/** Drafts stay in the editor session, not in the robot project. */
export const useCodeDrafts = create<CodeDrafts>((set) => ({
  drafts: {},
  edit: (key, base, text) => set((state) => ({ drafts: { ...state.drafts, [key]: { base: state.drafts[key]?.base ?? base, text } } })),
  useCurrentBase: (key, base) => set((state) => state.drafts[key]
    ? { drafts: { ...state.drafts, [key]: { ...state.drafts[key], base } } } : {}),
  reset: (key) => set((state) => {
    const { [key]: _removed, ...drafts } = state.drafts;
    return { drafts };
  }),
}));

/** Review and file read-back stay read-only. An inserted piece opens just Tempo's proposed block. */
export const generatedDraftText = (file: CodeFile): string | null =>
  file.generated?.ready ? file.generated.text
    : file.id === "deploy" || file.group === "writes" && file.copyOnly ? file.after : null;

export const draftKey = (file: CodeFile): string => {
  const { codebaseDir, defaultLang, wpilibYear } = useSettingsStore.getState();
  return JSON.stringify([workspaceGeneration(), useProjectStore.getState().generation, codebaseDir, defaultLang,
    wpilibYear, file.id, file.packId ?? null, file.generated?.destination.path ?? file.location?.path ?? null]);
};

export const changedDraft = (draft: CodeDraft | undefined, generated: string | null): boolean =>
  draft !== undefined && draft.text !== generated;

function outsideConfig(text: string, range: { start: number; end: number }, lang: Lang): string {
  const code = sourceMask(text.slice(0, range.start) + text.slice(range.end), lang).code;
  const imports = lang === "java" ? /\bimport\s+(?:static\s+)?[\w.$*]+\s*;/g : lang === "python"
    ? /^(?:from\s+[\w.]+\s+import\s+(?:\([^)]*\)|[^\n]*)|import\s+[^\n]*)$/gm : /^[ \t]*#include[^\n]*$/gm;
  return code.replace(imports, "").replace(/\s+/g, "");
}

/** Adopt only the robot configuration, never a whole edited file or a caller's drivetrain code. */
export async function applySetupDraft(key: string, file: CodeFile, draft: CodeDraft, stillGenerated: () => boolean): Promise<void> {
  const { codebaseDir, defaultLang } = useSettingsStore.getState();
  if (!canSaveWorkspaceEdits()) throw new Error("The workspace is not ready to save.");
  const robot = useRobotStore.getState().config;
  const current = () => draftKey(file) === key && useCodeDrafts.getState().drafts[key] === draft && stillGenerated()
    && useRobotStore.getState().config === robot && !liveOn(useCodeSyncStore.getState(), "setup");
  if (liveOn(useCodeSyncStore.getState(), "setup")) throw new Error("Turn off Live update for Robot config before applying a draft.");
  if (!current()) throw new Error("The generated code or its destination changed. Review the draft again.");
  const catalog = codebaseDir ? await readConnectedConstants(codebaseDir) : null;
  if (!current()) throw new Error("The generated code or its destination changed. Review the draft again.");
  const baseScope = catalog ? sourceConstantScope(draft.base, catalog, defaultLang) : undefined;
  const scope = catalog ? sourceConstantScope(draft.text, catalog, defaultLang) : undefined;
  const previous = discoverRobotConfig(draft.base, defaultLang, robot, baseScope?.values, draft.base, draft.base, baseScope);
  const incoming = discoverRobotConfig(draft.text, defaultLang, robot, scope?.values, draft.text, draft.text, scope);
  if (!previous || !incoming) throw new Error("The draft needs one TempoConfig declaration.");
  if (outsideConfig(draft.base, previous.range, defaultLang) !== outsideConfig(draft.text, incoming.range, defaultLang)) {
    throw new Error("Apply can change only the TempoConfig declaration. Copy or download other edits.");
  }
  await applyImportedConfig(incoming, current);
}
