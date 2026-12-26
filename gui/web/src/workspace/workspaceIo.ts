// Import and export workspace files through blob downloads and file inputs,
// supported by both browsers and the Tauri webview.
import { serializeWorkspace, parseWorkspace, applyWorkspace, type ApplyCounts } from "./workspace";
import { flushCodeBuffers } from "../code/useCodeBuffer";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { canSaveWorkspaceEdits } from "../features/bindings/bindingsStore";
import { isPathOpen, useEditorStore } from "../features/paths/pathEditorStore";
import { practiceSignal } from "../tutorial/signals";

/** serialize the workspace and trigger a download of tempo-workspace-<date>.json. */
export function downloadWorkspace(now: number = Date.now()): void {
  // An auto and its in-place path can both be waiting for autosave.
  if (canSaveWorkspaceEdits()) {
    flushCodeBuffers();
    const path = useEditorStore.getState();
    if (path.dirty && isPathOpen(path)) path.saveProject();
    const auto = useAutoEditorStore.getState();
    if (path.screen.view === "auto" && auto.dirty && auto.auto?.id === path.screen.id) auto.save();
  }
  const json = serializeWorkspace(now);
  practiceSignal({ kind: "workspace-export", contents: json });
  const blob = new Blob([json], { type: "application/json" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = `tempo-workspace-${new Date(now).toISOString().slice(0, 10)}.json`;
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
}

export type ImportResult = { ok: true; counts: ApplyCounts } | { ok: false; error: string };

/** read a picked file, validate it, and replace the workspace. */
export async function importWorkspaceFile(file: File): Promise<ImportResult> {
  let text: string;
  try {
    text = await file.text();
  } catch {
    return { ok: false, error: "Couldn't read that file." };
  }
  const res = parseWorkspace(text);
  if (!res.ok) return res;
  try {
    const counts = await applyWorkspace(res.bundle);
    practiceSignal({ kind: "workspace-import", contents: text });
    return { ok: true, counts };
  } catch (error) {
    return { ok: false, error: error instanceof Error ? error.message : "The workspace could not be saved." };
  }
}

/** open a file picker and import the chosen workspace. Resolves null if the user cancels. */
export function pickWorkspaceFile(): Promise<ImportResult | null> {
  return new Promise((resolve) => {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = "application/json,.json";
    input.onchange = async () => {
      const file = input.files?.[0];
      if (!file) return resolve(null);
      resolve(await importWorkspaceFile(file));
    };
    // a dismissed dialog fires no change event; the cancel event is the only
    // signal the browser gives.
    input.addEventListener("cancel", () => resolve(null));
    input.click();
  });
}
