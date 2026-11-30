// a path edited beside its auto shows in the auto's preview as it is edited:
// the path editor's plan stands in for the saved path's until the host
// clears it, by then planned from the saved path, and the path it was made
// from stands in for the saved one where the auto plans the drives beside it.
import type { PlanResult } from "../../planner/types";
import { autoPreviewAlliance, planInAlliance } from "../../planner/allianceFrame";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { useAutoEditorStore } from "./autoEditorStore";

/**
 * show `plan`, made for the path `pathId` in the path's own alliance frame, in
 * the open auto's preview and timeline in place of the planned one; null
 * shows the planned one again. The plan moves into the frame the auto
 * previews every path in, as the planned one was. `path` is the path as
 * edited, which the drives planned beside it start or end on (livePaths).
 */
export function pushLivePlan(pathId: string, plan: PlanResult | null, path?: PathProject | null): void {
  const editor = useAutoEditorStore.getState();
  if (!plan) { editor.setLivePlan(pathId, null); return; }
  const { paths, autos } = useProjectStore.getState();
  const saved = paths[pathId];
  const root = editor.auto?.root;
  if (!saved || !root) return;
  const alliance = autoPreviewAlliance(root, { pathById: (id) => paths[id], setlistRoot: (id) => autos[id]?.root });
  const pack = selectActivePack(usePackStore.getState());
  editor.setLivePlan(pathId, planInAlliance(plan, saved.origin ?? "blue", alliance, pack ?? saved), path);
}
