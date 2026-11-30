// background updates that change what a Code view emits wait for its draft.
// The path and auto Code views emit from the paths, the robot configuration
// and the default limits among their other inputs, and a change to any of
// them emits the code again over a draft that has not parsed. Code sync and
// the robot constants refresh check `draftHeld` before they apply an update,
// and try again once the draft is released.
import { isPathOpen, useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";

/** whether the open path or auto Code view holds a draft that has not parsed. */
export function draftHeld(): boolean {
  const editor = useEditorStore.getState();
  return (isPathOpen(editor) && editor.codeBlocked)
    || (editor.screen.view === "auto" && useAutoEditorStore.getState().codeBlocked);
}

/** calls `listener` each time the open Code view lets go of its draft: it parsed, or it was dropped. */
export function onDraftReleased(listener: () => void): () => void {
  let held = draftHeld();
  const check = () => {
    const now = draftHeld();
    if (held && !now) listener();
    held = now;
  };
  const stops = [useEditorStore.subscribe(check), useAutoEditorStore.subscribe(check)];
  return () => stops.forEach((stop) => stop());
}

/** whether the open path or auto Code view's last parse failed: what shows a hold follows it, as in the editors. */
export function useDraftInvalid(): boolean {
  const view = useEditorStore((s) => s.screen.view);
  const pathOpen = useEditorStore(isPathOpen);
  const path = useEditorStore((s) => s.codeInvalid);
  const auto = useAutoEditorStore((s) => s.codeInvalid);
  return (pathOpen && path) || (view === "auto" && auto);
}
