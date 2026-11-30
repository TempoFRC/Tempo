import { navigate } from "../../app/router";
import { useAutoEditorStore } from "./autoEditorStore";

/** leaves the auto editor for another screen; pending edits are saved first. */
export const openScreen = (screen: Parameters<typeof navigate>[0]) => { useAutoEditorStore.getState().save(); navigate(screen); };

/**
 * opens a path from the open auto on the Paths page. The Autos tab comes back
 * to the auto with the selection and undo history it has now (tabScreen),
 * unless the auto changes in between. Pending edits are saved first.
 */
export function openPathFromAuto(pathId: string): void {
  useAutoEditorStore.getState().park();
  navigate({ view: "path", id: pathId });
}
